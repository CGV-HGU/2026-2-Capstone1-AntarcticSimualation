// Origin-shift research, Stages 2–3.
// Stage 2 is read-only. Stage 3 shifts PhysX origin only in the isolated lab
// and only from the post-physics-step callback.
#define CARB_EXPORTS

// Isaac Sim's own native extensions use this PCH to import the matching USD
// stage and schema headers.
#include <pch/UsdPCH.h>

#include <carb/Framework.h>
#include <carb/PluginUtils.h>
#include <carb/logging/Log.h>
#include <omni/physx/IPhysx.h>
#include <omni/kit/IStageUpdate.h>
#include <PxPhysicsAPI.h>
#include <PxScene.h>
#include <pxr/usd/usdPhysics/scene.h>
#include <pxr/usd/usdUtils/stageCache.h>
#include <pxr/usd/usdGeom/xformable.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>
#include <vector>

const carb::PluginImplDesc g_kPluginDesc = {
    "physx.origin_shift.lab.plugin",
    "Stage-2 read-only PxScene acquisition experiment",
    "OmniARS Simulator",
    carb::PluginHotReload::eEnabled,
    "0.1.0",
};

// Carbonite plugins must export at least one interface.  This intentionally
// empty private interface exists only to host the lifecycle probe; it exposes
// no simulation-control capability.
struct IOriginShiftReadOnlyLab
{
    CARB_PLUGIN_INTERFACE("physx::origin_shift::IReadOnlyLab", 1, 0)
};

void fillInterface(IOriginShiftReadOnlyLab&) {}

CARB_PLUGIN_IMPL(g_kPluginDesc, IOriginShiftReadOnlyLab)
CARB_PLUGIN_IMPL_DEPS(omni::physx::IPhysx, omni::kit::IStageUpdate)

namespace
{
omni::physx::IPhysx* g_physx = nullptr;
omni::kit::StageUpdatePtr g_stageUpdate = nullptr;
omni::kit::StageUpdateNode* g_stageNode = nullptr;
omni::physx::SubscriptionId g_stepSubscription = omni::physx::kInvalidSubscriptionId;
pxr::UsdStageWeakPtr g_stage;
std::string g_scenePath;
uint64_t g_stepCount = 0;
uint32_t g_stageGeneration = 0;
bool g_started = false;
std::string g_lastReport = "not probed";

struct ActorState
{
    physx::PxTransform pose{ physx::PxIdentity };
    physx::PxVec3 linearVelocity{ 0.0f };
    physx::PxVec3 angularVelocity{ 0.0f };
    bool valid = false;
};

struct Stage3Plan
{
    bool armed = false;
    physx::PxVec3 shift{ 0.0f };
    uint32_t totalShifts = 0;
    uint32_t performedShifts = 0;
    uint64_t firstStep = 5;
    ActorState before;
    ActorState after;
    ActorState nextStep;
    ActorState staticBefore;
    ActorState staticAfter;
    ActorState staticNextStep;
    double usdBeforeX = NAN;
    double usdAfterX = NAN;
    double usdNextX = NAN;
    double shiftMilliseconds = 0.0;
    bool nextStepRecorded = false;
};

Stage3Plan g_stage3;

// Stage 4-B is deliberately restricted to physx_sync_lab.usda.  Modes are
// finite laboratory comparisons, not an automatic floating-origin controller.
enum class Step4Mode : uint32_t
{
    ePhysXOnly = 1,
    eUsdFrameOnly = 2,
    ePhysXAndUsdFrame = 3,
};

struct Stage4Plan
{
    bool armed = false;
    Step4Mode mode = Step4Mode::ePhysXOnly;
    physx::PxVec3 shift{ 0.0f };
    uint32_t totalShifts = 0;
    uint32_t performedShifts = 0;
    uint64_t firstStep = 5;
    uint64_t finalShiftStep = 0;
    uint64_t settleSteps = 60;
    ActorState dynamicBefore;
    ActorState dynamicImmediate;
    ActorState dynamicNext;
    ActorState dynamicSettled;
    ActorState staticBefore;
    ActorState staticImmediate;
    ActorState staticNext;
    ActorState staticSettled;
    double cubeUsdBefore = NAN;
    double cubeUsdImmediate = NAN;
    double cubeUsdNext = NAN;
    double cubeUsdSettled = NAN;
    double groundUsdBefore = NAN;
    double groundUsdImmediate = NAN;
    double groundUsdNext = NAN;
    double groundUsdSettled = NAN;
    double frameUsdBefore = NAN;
    double frameUsdImmediate = NAN;
    double frameUsdNext = NAN;
    double frameUsdSettled = NAN;
    double physxMilliseconds = 0.0;
    double usdMilliseconds = 0.0;
    bool immediateRecorded = false;
    bool nextRecorded = false;
    bool complete = false;
};

Stage4Plan g_stage4;

constexpr const char* kStep4FramePath = "/World/SimulationFrame";
constexpr const char* kStep4CubePath = "/World/SimulationFrame/DynamicCube";
constexpr const char* kStep4GroundPath = "/World/SimulationFrame/Ground";

void resetSceneReference(const char* reason)
{
    // getPhysXPtr() returns a non-owning pointer.  This plugin deliberately
    // does not cache it across callbacks or stage lifetime events.
    g_stage = nullptr;
    g_scenePath.clear();
    g_stepCount = 0;
    g_stage3 = {};
    g_stage4 = {};
    CARB_LOG_INFO("[OriginShift Step 2] scene reference reset: %s", reason);
}

physx::PxScene* acquireScene()
{
    if (!g_physx || g_scenePath.empty())
    {
        return nullptr;
    }
    return static_cast<physx::PxScene*>(
        g_physx->getPhysXPtr(pxr::SdfPath(g_scenePath), omni::physx::PhysXType::ePTScene));
}

bool readDynamicActorState(physx::PxScene* scene, ActorState& state)
{
    if (!scene)
    {
        return false;
    }
    const physx::PxU32 count = scene->getNbActors(physx::PxActorTypeFlag::eRIGID_DYNAMIC);
    if (count == 0)
    {
        return false;
    }
    std::vector<physx::PxActor*> actors(count);
    if (scene->getActors(physx::PxActorTypeFlag::eRIGID_DYNAMIC, actors.data(), count) == 0)
    {
        return false;
    }
    auto* body = actors.front()->is<physx::PxRigidDynamic>();
    if (!body)
    {
        return false;
    }
    state.pose = body->getGlobalPose();
    state.linearVelocity = body->getLinearVelocity();
    state.angularVelocity = body->getAngularVelocity();
    state.valid = true;
    return true;
}

bool readStaticActorState(physx::PxScene* scene, ActorState& state)
{
    if (!scene)
    {
        return false;
    }
    const physx::PxU32 count = scene->getNbActors(physx::PxActorTypeFlag::eRIGID_STATIC);
    if (count == 0)
    {
        return false;
    }
    std::vector<physx::PxActor*> actors(count);
    if (scene->getActors(physx::PxActorTypeFlag::eRIGID_STATIC, actors.data(), count) == 0)
    {
        return false;
    }
    auto* body = actors.front()->is<physx::PxRigidStatic>();
    if (!body)
    {
        return false;
    }
    state.pose = body->getGlobalPose();
    state.valid = true;
    return true;
}

double readUsdDynamicCubeX()
{
    if (!g_stage)
    {
        return NAN;
    }
    const pxr::UsdPrim cube = g_stage->GetPrimAtPath(pxr::SdfPath("/World/DynamicCube"));
    if (!cube)
    {
        return NAN;
    }
    return pxr::UsdGeomXformable(cube).ComputeLocalToWorldTransform(pxr::UsdTimeCode::Default()).ExtractTranslation()[0];
}

double readUsdWorldX(const char* path)
{
    if (!g_stage)
    {
        return NAN;
    }
    const pxr::UsdPrim prim = g_stage->GetPrimAtPath(pxr::SdfPath(path));
    if (!prim)
    {
        return NAN;
    }
    return pxr::UsdGeomXformable(prim).ComputeLocalToWorldTransform(pxr::UsdTimeCode::Default()).ExtractTranslation()[0];
}

bool translateStep4Frame(const physx::PxVec3& shift)
{
    if (!g_stage)
    {
        return false;
    }
    const pxr::UsdPrim frame = g_stage->GetPrimAtPath(pxr::SdfPath(kStep4FramePath));
    const pxr::UsdAttribute translate = frame ? frame.GetAttribute(pxr::TfToken("xformOp:translate")) : pxr::UsdAttribute();
    if (!translate)
    {
        return false;
    }
    pxr::GfVec3d value(0.0);
    if (!translate.Get(&value, pxr::UsdTimeCode::Default()))
    {
        return false;
    }
    // Stage coordinates must receive the same world displacement as PhysX:
    // PxScene::shiftOrigin(+Delta) moves actors by -Delta.
    return translate.Set(value - pxr::GfVec3d(shift.x, shift.y, shift.z), pxr::UsdTimeCode::Default());
}

const char* step4ModeName(Step4Mode mode)
{
    switch (mode)
    {
    case Step4Mode::ePhysXOnly: return "physx_only";
    case Step4Mode::eUsdFrameOnly: return "usd_frame_only";
    case Step4Mode::ePhysXAndUsdFrame: return "physx_plus_usd_frame";
    }
    return "invalid";
}

// Stage 5-A-4 native inspection.  Every function in this block is a direct
// PhysX *read* after a completed step or while the World is paused.  It never
// writes an actor, joint, shape, material, scene flag, contact callback, or
// controller target.  Contact impulses are intentionally not fabricated here:
// PxScene/IPhysx has no safe pull-style public API for those data at an
// arbitrary time, and installing a PxSimulationEventCallback would replace
// the callback owned by Omni PhysX.
const char* axisName(physx::PxArticulationAxis::Enum axis)
{
    switch (axis)
    {
    case physx::PxArticulationAxis::eTWIST: return "twist";
    case physx::PxArticulationAxis::eSWING1: return "swing1";
    case physx::PxArticulationAxis::eSWING2: return "swing2";
    case physx::PxArticulationAxis::eX: return "x";
    case physx::PxArticulationAxis::eY: return "y";
    case physx::PxArticulationAxis::eZ: return "z";
    default: return "unknown";
    }
}

std::string jsonEscape(const char* value)
{
    std::string out;
    for (const char* p = value ? value : ""; *p; ++p)
    {
        if (*p == '\\' || *p == '"') out.push_back('\\');
        out.push_back(*p);
    }
    return out;
}

void appendVec3(std::ostringstream& out, const physx::PxVec3& v)
{
    out << '[' << v.x << ',' << v.y << ',' << v.z << ']';
}

void appendTransform(std::ostringstream& out, const physx::PxTransform& t)
{
    out << "{\"p\":";
    appendVec3(out, t.p);
    out << ",\"q\":[" << t.q.w << ',' << t.q.x << ',' << t.q.y << ',' << t.q.z << "]}";
}

void appendMaterials(std::ostringstream& out, const physx::PxRigidActor& actor)
{
    out << '[';
    const physx::PxU32 shapeCount = actor.getNbShapes();
    std::vector<physx::PxShape*> shapes(shapeCount);
    if (shapeCount) actor.getShapes(shapes.data(), shapeCount);
    bool first = true;
    for (physx::PxShape* shape : shapes)
    {
        if (!shape) continue;
        const physx::PxU32 materialCount = shape->getNbMaterials();
        std::vector<physx::PxMaterial*> materials(materialCount);
        if (materialCount) shape->getMaterials(materials.data(), materialCount);
        for (physx::PxMaterial* material : materials)
        {
            if (!material) continue;
            if (!first) out << ',';
            first = false;
            out << "{\"shape_type\":" << static_cast<uint32_t>(shape->getGeometry().getType())
                << ",\"static_friction\":" << material->getStaticFriction()
                << ",\"dynamic_friction\":" << material->getDynamicFriction()
                << ",\"restitution\":" << material->getRestitution()
                << ",\"friction_combine\":" << static_cast<uint32_t>(material->getFrictionCombineMode())
                << ",\"restitution_combine\":" << static_cast<uint32_t>(material->getRestitutionCombineMode())
                << '}';
        }
    }
    out << ']';
}

bool writeNativeArticulationSnapshot(const char* label)
{
    auto* scene = acquireScene();
    if (!scene)
    {
        g_lastReport = "{\"ok\":false,\"error\":\"PxScene unavailable\"}";
        return false;
    }
    const physx::PxU32 count = scene->getNbArticulations();
    std::vector<physx::PxArticulationReducedCoordinate*> articulations(count);
    if (count) scene->getArticulations(articulations.data(), count);
    physx::PxArticulationReducedCoordinate* articulation = nullptr;
    physx::PxU32 bestLinks = 0;
    for (auto* candidate : articulations)
    {
        if (candidate && candidate->getNbLinks() > bestLinks)
        {
            articulation = candidate;
            bestLinks = candidate->getNbLinks();
        }
    }
    std::ostringstream out;
    out << std::fixed << std::setprecision(7);
    out << "{\"ok\":true,\"label\":\"" << jsonEscape(label) << "\",\"scene_timestamp\":"
        << scene->getTimestamp() << ",\"articulation_count\":" << count
        << ",\"contact_pull_api\":\"unavailable_without_replacing_Omni_callback\"";
    if (!articulation)
    {
        out << ",\"articulation\":null}";
        g_lastReport = out.str();
        return true;
    }
    physx::PxU32 positionIterations = 0, velocityIterations = 0;
    articulation->getSolverIterationCounts(positionIterations, velocityIterations);
    std::vector<physx::PxArticulationLink*> links(bestLinks);
    articulation->getLinks(links.data(), bestLinks);
    out << ",\"articulation\":{\"name\":\"" << jsonEscape(articulation->getName())
        << "\",\"link_count\":" << bestLinks << ",\"dof_count\":" << articulation->getDofs()
        << ",\"sleeping\":" << (articulation->isSleeping() ? "true" : "false")
        << ",\"wake_counter\":" << articulation->getWakeCounter()
        << ",\"solver_position_iterations\":" << positionIterations
        << ",\"solver_velocity_iterations\":" << velocityIterations << ",\"links\":[";
    bool firstLink = true;
    const physx::PxArticulationAxis::Enum axes[] = {
        physx::PxArticulationAxis::eTWIST, physx::PxArticulationAxis::eSWING1,
        physx::PxArticulationAxis::eSWING2, physx::PxArticulationAxis::eX,
        physx::PxArticulationAxis::eY, physx::PxArticulationAxis::eZ };
    for (auto* link : links)
    {
        if (!link) continue;
        if (!firstLink) out << ',';
        firstLink = false;
        out << "{\"name\":\"" << jsonEscape(link->getName()) << "\",\"index\":" << link->getLinkIndex()
            << ",\"pose\":";
        appendTransform(out, link->getGlobalPose());
        out << ",\"linear_velocity\":";
        appendVec3(out, link->getLinearVelocity());
        out << ",\"angular_velocity\":";
        appendVec3(out, link->getAngularVelocity());
        out << ",\"shape_count\":" << link->getNbShapes() << ",\"materials\":";
        appendMaterials(out, *link);
        auto* joint = link->getInboundJoint();
        if (!joint)
        {
            out << ",\"joint\":null}";
            continue;
        }
        out << ",\"joint\":{\"type\":" << static_cast<uint32_t>(joint->getJointType())
            << ",\"dof\":" << link->getInboundJointDof() << ",\"axes\":[";
        bool firstAxis = true;
        for (auto axis : axes)
        {
            const auto motion = joint->getMotion(axis);
            if (!firstAxis) out << ',';
            firstAxis = false;
            const physx::PxArticulationDrive drive = joint->getDriveParams(axis);
            const physx::PxArticulationLimit limit = joint->getLimitParams(axis);
            out << "{\"axis\":\"" << axisName(axis) << "\",\"motion\":" << static_cast<uint32_t>(motion)
                << ",\"position\":" << joint->getJointPosition(axis)
                << ",\"velocity\":" << joint->getJointVelocity(axis)
                << ",\"drive_target\":" << joint->getDriveTarget(axis)
                << ",\"drive_velocity\":" << joint->getDriveVelocity(axis)
                << ",\"stiffness\":" << drive.stiffness << ",\"damping\":" << drive.damping
                << ",\"max_force\":" << drive.maxForce << ",\"drive_type\":" << static_cast<uint32_t>(drive.driveType)
                << ",\"limit_low\":" << limit.low << ",\"limit_high\":" << limit.high << '}';
        }
        out << "]}}";
    }
    out << "]},\"static_materials\":[";
    const physx::PxU32 staticCount = scene->getNbActors(physx::PxActorTypeFlag::eRIGID_STATIC);
    std::vector<physx::PxActor*> statics(staticCount);
    if (staticCount) scene->getActors(physx::PxActorTypeFlag::eRIGID_STATIC, statics.data(), staticCount);
    bool firstStatic = true;
    for (auto* actor : statics)
    {
        auto* body = actor ? actor->is<physx::PxRigidStatic>() : nullptr;
        if (!body) continue;
        if (!firstStatic) out << ',';
        firstStatic = false;
        out << "{\"name\":\"" << jsonEscape(body->getName()) << "\",\"pose\":";
        appendTransform(out, body->getGlobalPose());
        out << ",\"shape_count\":" << body->getNbShapes() << ",\"materials\":";
        appendMaterials(out, *body);
        out << '}';
    }
    out << "]}";
    g_lastReport = out.str();
    CARB_LOG_INFO("[OriginShift Step 5-A-4] native snapshot %s: articulation=%u links=%u", label ? label : "", count, bestLinks);
    return true;
}

void recordStep4Usd(double& cube, double& ground, double& frame)
{
    cube = readUsdWorldX(kStep4CubePath);
    ground = readUsdWorldX(kStep4GroundPath);
    frame = readUsdWorldX(kStep4FramePath);
}

void writeStage4Report(const char* phase)
{
    const auto& plan = g_stage4;
    const physx::PxVec3 offset = plan.shift * static_cast<float>(plan.performedShifts);
    const float dxNext = (plan.dynamicNext.pose.p - plan.staticNext.pose.p).magnitude();
    const float dxSettled = (plan.dynamicSettled.pose.p - plan.staticSettled.pose.p).magnitude();
    char report[4096] = {};
    std::snprintf(
        report, sizeof(report),
        "[OriginShift Step 4-B] %s | mode=%s | shifts=%u | Delta=(%.3f,%.3f,%.3f) | GlobalOffset=(%.3f,%.3f,%.3f) | "
        "Dyn PhysX before/immediate/next/settled=(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f) | "
        "Static PhysX before/immediate/next/settled=(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f) | "
        "USD cube before/immediate/next/settled=%.3f/%.3f/%.3f/%.3f | "
        "USD ground before/immediate/next/settled=%.3f/%.3f/%.3f/%.3f | "
        "USD frame before/immediate/next/settled=%.3f/%.3f/%.3f/%.3f | "
        "RelativeDistance next/settled=%.4f/%.4f | Dyn V settled=(%.5f,%.5f,%.5f) | shift_ms=%.4f | usd_frame_ms=%.4f",
        phase, step4ModeName(plan.mode), plan.performedShifts, plan.shift.x, plan.shift.y, plan.shift.z,
        offset.x, offset.y, offset.z,
        plan.dynamicBefore.pose.p.x, plan.dynamicBefore.pose.p.y, plan.dynamicBefore.pose.p.z,
        plan.dynamicImmediate.pose.p.x, plan.dynamicImmediate.pose.p.y, plan.dynamicImmediate.pose.p.z,
        plan.dynamicNext.pose.p.x, plan.dynamicNext.pose.p.y, plan.dynamicNext.pose.p.z,
        plan.dynamicSettled.pose.p.x, plan.dynamicSettled.pose.p.y, plan.dynamicSettled.pose.p.z,
        plan.staticBefore.pose.p.x, plan.staticBefore.pose.p.y, plan.staticBefore.pose.p.z,
        plan.staticImmediate.pose.p.x, plan.staticImmediate.pose.p.y, plan.staticImmediate.pose.p.z,
        plan.staticNext.pose.p.x, plan.staticNext.pose.p.y, plan.staticNext.pose.p.z,
        plan.staticSettled.pose.p.x, plan.staticSettled.pose.p.y, plan.staticSettled.pose.p.z,
        plan.cubeUsdBefore, plan.cubeUsdImmediate, plan.cubeUsdNext, plan.cubeUsdSettled,
        plan.groundUsdBefore, plan.groundUsdImmediate, plan.groundUsdNext, plan.groundUsdSettled,
        plan.frameUsdBefore, plan.frameUsdImmediate, plan.frameUsdNext, plan.frameUsdSettled,
        dxNext, dxSettled, plan.dynamicSettled.linearVelocity.x, plan.dynamicSettled.linearVelocity.y,
        plan.dynamicSettled.linearVelocity.z, plan.physxMilliseconds, plan.usdMilliseconds);
    g_lastReport = report;
    CARB_LOG_INFO("%s", report);
}

void processStage4(physx::PxScene* scene)
{
    auto& plan = g_stage4;
    if (!plan.armed || g_stepCount < plan.firstStep || !scene)
    {
        return;
    }
    if (!plan.dynamicBefore.valid)
    {
        readDynamicActorState(scene, plan.dynamicBefore);
        readStaticActorState(scene, plan.staticBefore);
        recordStep4Usd(plan.cubeUsdBefore, plan.groundUsdBefore, plan.frameUsdBefore);
    }

    if (plan.performedShifts < plan.totalShifts)
    {
        // Both operations occur after a completed physics step.  The values
        // immediately following them are sampled before Omni PhysX receives
        // the parent USD transform on the following update.
        if (plan.mode == Step4Mode::ePhysXOnly || plan.mode == Step4Mode::ePhysXAndUsdFrame)
        {
            const auto begin = std::chrono::steady_clock::now();
            scene->shiftOrigin(plan.shift);
            const auto end = std::chrono::steady_clock::now();
            plan.physxMilliseconds += std::chrono::duration<double, std::milli>(end - begin).count();
        }
        if (plan.mode == Step4Mode::eUsdFrameOnly || plan.mode == Step4Mode::ePhysXAndUsdFrame)
        {
            const auto begin = std::chrono::steady_clock::now();
            if (!translateStep4Frame(plan.shift))
            {
                plan.armed = false;
                g_lastReport = "[OriginShift Step 4-B] FAILED: SimulationFrame translation write failed";
                return;
            }
            const auto end = std::chrono::steady_clock::now();
            plan.usdMilliseconds += std::chrono::duration<double, std::milli>(end - begin).count();
        }
        ++plan.performedShifts;
        plan.finalShiftStep = g_stepCount;
        if (plan.performedShifts == plan.totalShifts)
        {
            readDynamicActorState(scene, plan.dynamicImmediate);
            readStaticActorState(scene, plan.staticImmediate);
            recordStep4Usd(plan.cubeUsdImmediate, plan.groundUsdImmediate, plan.frameUsdImmediate);
            plan.immediateRecorded = true;
        }
        return;
    }

    if (!plan.nextRecorded && g_stepCount == plan.finalShiftStep + 1)
    {
        readDynamicActorState(scene, plan.dynamicNext);
        readStaticActorState(scene, plan.staticNext);
        recordStep4Usd(plan.cubeUsdNext, plan.groundUsdNext, plan.frameUsdNext);
        plan.nextRecorded = true;
        return;
    }
    if (plan.nextRecorded && g_stepCount >= plan.finalShiftStep + plan.settleSteps)
    {
        readDynamicActorState(scene, plan.dynamicSettled);
        readStaticActorState(scene, plan.staticSettled);
        recordStep4Usd(plan.cubeUsdSettled, plan.groundUsdSettled, plan.frameUsdSettled);
        plan.complete = true;
        plan.armed = false;
        writeStage4Report("post-shift settle");
    }
}

void writeStage3Report(const char* phase)
{
    const auto& before = g_stage3.before;
    const auto& after = g_stage3.after;
    const auto& next = g_stage3.nextStep;
    const auto& staticBefore = g_stage3.staticBefore;
    const auto& staticAfter = g_stage3.staticAfter;
    const auto& staticNext = g_stage3.staticNextStep;
    const physx::PxVec3 accumulated = g_stage3.shift * static_cast<float>(g_stage3.performedShifts);
    const physx::PxVec3 expected = before.pose.p - accumulated;
    const float positionError = after.valid ? (after.pose.p - expected).magnitude() : NAN;
    const float linearVelocityDelta = (before.valid && after.valid)
        ? (after.linearVelocity - before.linearVelocity).magnitude() : NAN;
    const float angularVelocityDelta = (before.valid && after.valid)
        ? (after.angularVelocity - before.angularVelocity).magnitude() : NAN;
    const float orientationDot = (before.valid && after.valid)
        ? std::fabs(before.pose.q.dot(after.pose.q)) : NAN;
    char report[2048] = {};
    std::snprintf(
        report, sizeof(report),
        "[OriginShift Step 3] %s | shifts=%u | Shift=(%.3f,%.3f,%.3f) | "
        "PhysX before P=(%.3f,%.3f,%.3f) V=(%.5f,%.5f,%.5f) W=(%.5f,%.5f,%.5f) | "
        "PhysX after P=(%.3f,%.3f,%.3f) V=(%.5f,%.5f,%.5f) W=(%.5f,%.5f,%.5f) | "
        "Expected P=(%.3f,%.3f,%.3f) | PositionError=%.7f | VelocityDelta=(%.7f,%.7f) | OrientationDot=%.7f | "
        "PhysX next-step P=(%.3f,%.3f,%.3f) | Static P before/after/next=(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f)/(%.3f,%.3f,%.3f) | "
        "USD X before/after/next=(%.3f,%.3f,%.3f) | shift_ms=%.4f",
        phase, g_stage3.performedShifts, g_stage3.shift.x, g_stage3.shift.y, g_stage3.shift.z,
        before.pose.p.x, before.pose.p.y, before.pose.p.z, before.linearVelocity.x, before.linearVelocity.y,
        before.linearVelocity.z, before.angularVelocity.x, before.angularVelocity.y, before.angularVelocity.z,
        after.pose.p.x, after.pose.p.y, after.pose.p.z, after.linearVelocity.x, after.linearVelocity.y,
        after.linearVelocity.z, after.angularVelocity.x, after.angularVelocity.y, after.angularVelocity.z,
        expected.x, expected.y, expected.z, positionError, linearVelocityDelta, angularVelocityDelta, orientationDot,
        next.pose.p.x, next.pose.p.y, next.pose.p.z,
        staticBefore.pose.p.x, staticBefore.pose.p.y, staticBefore.pose.p.z,
        staticAfter.pose.p.x, staticAfter.pose.p.y, staticAfter.pose.p.z,
        staticNext.pose.p.x, staticNext.pose.p.y, staticNext.pose.p.z,
        g_stage3.usdBeforeX, g_stage3.usdAfterX, g_stage3.usdNextX,
        g_stage3.shiftMilliseconds);
    g_lastReport = report;
}

bool findPhysicsScenePath()
{
    if (!g_stage)
    {
        return false;
    }
    for (const pxr::UsdPrim& prim : g_stage->Traverse())
    {
        if (prim.IsA<pxr::UsdPhysicsScene>())
        {
            g_scenePath = prim.GetPath().GetString();
            return true;
        }
    }
    return false;
}

void logSceneSnapshot(const char* phase)
{
    if (!g_physx || g_scenePath.empty())
    {
        g_lastReport = "probe unavailable: IPhysx or USD PhysicsScene path is unavailable";
        return;
    }

    // Reacquire at every read; no ownership transfer, delete, release, or
    // retained PxScene pointer is involved.
    const auto* scene = acquireScene();
    if (!scene)
    {
        g_lastReport = std::string(phase) + ": PxScene Pointer: NULL (PhysX scene not ready yet)";
        CARB_LOG_WARN("[OriginShift Step 2] %s: PxScene Pointer: NULL (PhysX scene not ready yet)", phase);
        return;
    }

    const physx::PxVec3 gravity = scene->getGravity();
    const physx::PxU32 dynamicActors = scene->getNbActors(physx::PxActorTypeFlag::eRIGID_DYNAMIC);
    const physx::PxU32 articulations = scene->getNbArticulations();
    const physx::PxU32 timestamp = scene->getTimestamp();
    char report[512] = {};
    std::snprintf(
        report, sizeof(report),
        "%s | Path=%s | PxScene Pointer: VALID | Gravity=(%.3f, %.3f, %.3f) | Dynamic Actor Count=%u | "
        "Articulation Count=%u | Physics Timestamp=%u",
        phase, g_scenePath.c_str(), gravity.x, gravity.y, gravity.z, dynamicActors, articulations, timestamp);
    g_lastReport = report;
    CARB_LOG_INFO(
        "[OriginShift Step 2] %s | Path=%s | PxScene Pointer: VALID (%p) | Gravity=(%.3f, %.3f, %.3f) | "
        "Dynamic Actor Count=%u | Articulation Count=%u | Physics Timestamp=%u",
        phase, g_scenePath.c_str(), static_cast<const void*>(scene), gravity.x, gravity.y, gravity.z,
        dynamicActors, articulations, timestamp);
}

void onAttach(long int stageId, double, void*)
{
    resetSceneReference("stage attached");
    g_stage = pxr::UsdUtilsStageCache::Get().Find(pxr::UsdStageCache::Id::FromLongInt(stageId));
    ++g_stageGeneration;
    if (findPhysicsScenePath())
    {
        CARB_LOG_INFO("[OriginShift Step 2] USD PhysicsScene Path: %s (generation %u)",
                      g_scenePath.c_str(), g_stageGeneration);
    }
    else
    {
        CARB_LOG_WARN("[OriginShift Step 2] USD PhysicsScene Path: NOT FOUND");
    }
}

void onDetach(void*)
{
    resetSceneReference("stage detached");
}

void onPhysicsStep(float, void*)
{
    if (g_scenePath.empty())
    {
        if (!findPhysicsScenePath())
        {
            return;
        }
        CARB_LOG_INFO("[OriginShift Step 2] USD PhysicsScene Path late-discovered: %s", g_scenePath.c_str());
    }
    ++g_stepCount;
    if (g_stepCount == 1)
    {
        logSceneSnapshot("first post-step read");
    }
    else if (g_stepCount == 5)
    {
        logSceneSnapshot("after five physics steps");
    }

    // Stage 4-B is independent of the legacy Stage-3 plan below.  It must be
    // evaluated even when no Stage-3 shift is armed.
    if (g_stage4.armed)
    {
        processStage4(acquireScene());
    }

    // This callback executes right *after* a completed physics step (the
    // IPhysx API contract for preStep=false).  The experiment therefore never
    // calls shiftOrigin during PhysX simulate/fetchResults execution.
    if (!g_stage3.armed || g_stepCount < g_stage3.firstStep)
    {
        return;
    }
    auto* scene = acquireScene();
    if (!scene)
    {
        g_stage3.armed = false;
        g_lastReport = "[OriginShift Step 3] FAILED: PxScene became unavailable before shift";
        return;
    }
    if (!g_stage3.before.valid)
    {
        g_stage3.usdBeforeX = readUsdDynamicCubeX();
        if (!readDynamicActorState(scene, g_stage3.before))
        {
            g_stage3.armed = false;
            g_lastReport = "[OriginShift Step 3] FAILED: no dynamic actor available";
            return;
        }
        readStaticActorState(scene, g_stage3.staticBefore);
        // A zero-count plan is the no-shift control case.  Preserve a complete
        // before/after record and wait for the following post-step callback.
        if (g_stage3.totalShifts == 0)
        {
            g_stage3.after = g_stage3.before;
            g_stage3.usdAfterX = g_stage3.usdBeforeX;
            return;
        }
    }
    if (g_stage3.performedShifts < g_stage3.totalShifts)
    {
        const auto start = std::chrono::steady_clock::now();
        scene->shiftOrigin(g_stage3.shift);
        const auto end = std::chrono::steady_clock::now();
        g_stage3.shiftMilliseconds += std::chrono::duration<double, std::milli>(end - start).count();
        ++g_stage3.performedShifts;
        if (g_stage3.performedShifts == g_stage3.totalShifts)
        {
            g_stage3.usdAfterX = readUsdDynamicCubeX();
            readDynamicActorState(scene, g_stage3.after);
            readStaticActorState(scene, g_stage3.staticAfter);
        }
        return;
    }
    if (!g_stage3.nextStepRecorded)
    {
        g_stage3.usdNextX = readUsdDynamicCubeX();
        readDynamicActorState(scene, g_stage3.nextStep);
        readStaticActorState(scene, g_stage3.staticNextStep);
        g_stage3.nextStepRecorded = true;
        g_stage3.armed = false;
        writeStage3Report("post-shift next physics step");
    }
}
}

void startReadOnlyProbe()
{
    if (g_started)
    {
        return;
    }
    g_physx = carb::getCachedInterface<omni::physx::IPhysx>();
    if (g_physx == nullptr)
    {
        CARB_LOG_ERROR("[origin-shift-lab] FAILED: omni::physx::IPhysx unavailable");
        return;
    }
    const auto desc = g_physx->getInterfaceDesc();
    CARB_LOG_INFO("[OriginShift Step 2] IPhysx Interface: OK (%s %u.%u)", desc.name, desc.version.major,
                  desc.version.minor);

    auto* stageUpdateInterface = carb::getCachedInterface<omni::kit::IStageUpdate>();
    if (!stageUpdateInterface)
    {
        CARB_LOG_ERROR("[OriginShift Step 2] FAILED: IStageUpdate interface unavailable");
        return;
    }
    g_stageUpdate = stageUpdateInterface->getStageUpdate();
    if (!g_stageUpdate)
    {
        CARB_LOG_ERROR("[OriginShift Step 2] FAILED: IStageUpdate unavailable");
        return;
    }

    omni::kit::StageUpdateNodeDesc nodeDesc = {};
    nodeDesc.displayName = "OriginShift Step 2 Read-only Probe";
    nodeDesc.order = 100; // after PhysX stage attachment
    nodeDesc.onAttach = onAttach;
    nodeDesc.onDetach = onDetach;
    g_stageNode = g_stageUpdate->createStageUpdateNode(nodeDesc);
    if (!g_stageNode)
    {
        CARB_LOG_ERROR("[OriginShift Step 2] FAILED: unable to create stage-update node");
        return;
    }
    g_stepSubscription = g_physx->subscribePhysicsOnStepEvents(false, 100, onPhysicsStep, nullptr);
    g_started = true;
    CARB_LOG_INFO("[OriginShift Step 2] read-only probe ready; no shiftOrigin call is present");
}

void stopReadOnlyProbe()
{
    if (!g_started)
    {
        return;
    }
    if (g_physx && g_stepSubscription != omni::physx::kInvalidSubscriptionId)
    {
        g_physx->unsubscribePhysicsOnStepEvents(g_stepSubscription);
        g_stepSubscription = omni::physx::kInvalidSubscriptionId;
    }
    if (g_stageUpdate && g_stageNode)
    {
        g_stageUpdate->destroyStageUpdateNode(g_stageNode);
        g_stageNode = nullptr;
    }
    resetSceneReference("plugin shutdown");
    g_stageUpdate = nullptr;
    g_physx = nullptr;
    g_started = false;
    CARB_LOG_INFO("[OriginShift Step 2] shutdown complete");
}

// The experiment runner calls these two C exports after Kit registers this
// native plugin.  This makes the lab lifecycle deterministic without exposing
// any simulation-control API.  A normal Carbonite interface acquisition still
// invokes the standard callbacks below.
CARB_EXPORT uint32_t originShiftLabStart()
{
    const bool wasStarted = g_started;
    startReadOnlyProbe();
    // Deliberately a simple status value for the isolated Python runner:
    // 1 = probe is active, 0 = a required interface was unavailable.
    // This is not a PhysX control interface.
    return g_started ? (wasStarted ? 2u : 1u) : 0u;
}

// The runner passes the active Kit StageCache id.  The C++ extension obtains
// the matching UsdStage and discovers the UsdPhysicsScene itself; Python never
// supplies a PhysicsScene path or a PhysX pointer.
CARB_EXPORT uint32_t originShiftLabAttachStage(long int stageId)
{
    if (!g_started)
    {
        g_lastReport = "probe inactive";
        return 0u;
    }
    onAttach(stageId, 1.0, nullptr);
    if (g_scenePath.empty())
    {
        g_lastReport = "USD PhysicsScene Path: NOT FOUND";
        return 0u;
    }
    return 1u;
}

CARB_EXPORT uint32_t originShiftLabSnapshot(const char* phase)
{
    if (!g_started || g_scenePath.empty())
    {
        g_lastReport = "probe unavailable: attach an active stage before snapshot";
        return 0u;
    }
    logSceneSnapshot(phase ? phase : "manual read-only snapshot");
    return g_lastReport.find("PxScene Pointer: VALID") != std::string::npos ? 1u : 0u;
}

// 5-A-4: encoded JSON is returned through the existing report buffer.  This
// export is deliberately read-only and must be called only after world.step()
// returns or while World is paused.
CARB_EXPORT uint32_t originShiftLabNativeSnapshot(const char* label)
{
    if (!g_started || g_scenePath.empty())
    {
        g_lastReport = "{\"ok\":false,\"error\":\"probe inactive or stage detached\"}";
        return 0u;
    }
    return writeNativeArticulationSnapshot(label ? label : "native_snapshot") ? 1u : 0u;
}

CARB_EXPORT const char* originShiftLabGetLastReport()
{
    return g_lastReport.c_str();
}

CARB_EXPORT void originShiftLabDetachStage()
{
    onDetach(nullptr);
}

// Stage-3 control is deliberately available only to the isolated experiment
// runner.  It schedules a fixed finite number of shifts; it does not contain
// autonomous/floating-origin logic and cannot target the production stage.
CARB_EXPORT uint32_t originShiftLabScheduleShift(float x, float y, float z, uint32_t count)
{
    if (!g_started || g_scenePath.empty() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    {
        g_lastReport = "[OriginShift Step 3] FAILED: invalid schedule or inactive stage";
        return 0u;
    }
    g_stage3 = {};
    g_stage3.armed = true;
    g_stage3.shift = physx::PxVec3(x, y, z);
    g_stage3.totalShifts = count;
    g_stage3.firstStep = 5;
    g_lastReport = "[OriginShift Step 3] scheduled for post-step execution";
    return 1u;
}

CARB_EXPORT uint32_t originShiftLabStage3Complete()
{
    return g_stage3.nextStepRecorded ? 1u : 0u;
}

// Stage-4B experiment control.  mode is intentionally a closed three-value
// set: 1=PhysX only, 2=USD SimulationFrame only, 3=both.
CARB_EXPORT uint32_t originShiftLabScheduleStep4(uint32_t mode, float x, float y, float z, uint32_t count)
{
    if (!g_started || g_scenePath.empty() || count == 0 || mode < 1 || mode > 3 ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: invalid schedule or inactive stage";
        return 0u;
    }
    if (!g_stage || !g_stage->GetPrimAtPath(pxr::SdfPath(kStep4FramePath)) ||
        !g_stage->GetPrimAtPath(pxr::SdfPath(kStep4CubePath)) ||
        !g_stage->GetPrimAtPath(pxr::SdfPath(kStep4GroundPath)))
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: this plan requires physx_sync_lab.usda";
        return 0u;
    }
    g_stage4 = {};
    g_stage4.armed = true;
    g_stage4.mode = static_cast<Step4Mode>(mode);
    g_stage4.shift = physx::PxVec3(x, y, z);
    g_stage4.totalShifts = count;
    g_stage4.firstStep = 5;
    g_lastReport = "[OriginShift Step 4-B] scheduled for post-step execution";
    return 1u;
}

CARB_EXPORT uint32_t originShiftLabStep4Complete()
{
    return g_stage4.complete ? 1u : 0u;
}

// Direct Stage-4B controls used only by the isolated Python laboratory runner.
// They are invoked after app.update() has returned, i.e. outside PhysX
// simulate/fetchResults.  This avoids making the experiment depend on the
// delivery of an optional on-step notification.
CARB_EXPORT uint32_t originShiftLabStep4ApplyNow(uint32_t mode, float x, float y, float z, uint32_t count)
{
    if (!g_started || g_scenePath.empty() || count == 0 || mode < 1 || mode > 3 ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: invalid direct operation";
        return 0u;
    }
    auto* scene = acquireScene();
    if (!scene)
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: PxScene unavailable for direct post-step operation";
        return 0u;
    }
    g_stage4 = {};
    g_stage4.mode = static_cast<Step4Mode>(mode);
    g_stage4.shift = physx::PxVec3(x, y, z);
    g_stage4.totalShifts = count;
    readDynamicActorState(scene, g_stage4.dynamicBefore);
    readStaticActorState(scene, g_stage4.staticBefore);
    recordStep4Usd(g_stage4.cubeUsdBefore, g_stage4.groundUsdBefore, g_stage4.frameUsdBefore);
    for (uint32_t i = 0; i < count; ++i)
    {
        if (g_stage4.mode == Step4Mode::ePhysXOnly || g_stage4.mode == Step4Mode::ePhysXAndUsdFrame)
        {
            const auto begin = std::chrono::steady_clock::now();
            scene->shiftOrigin(g_stage4.shift);
            const auto end = std::chrono::steady_clock::now();
            g_stage4.physxMilliseconds += std::chrono::duration<double, std::milli>(end - begin).count();
        }
        if (g_stage4.mode == Step4Mode::eUsdFrameOnly || g_stage4.mode == Step4Mode::ePhysXAndUsdFrame)
        {
            const auto begin = std::chrono::steady_clock::now();
            if (!translateStep4Frame(g_stage4.shift))
            {
                g_lastReport = "[OriginShift Step 4-B] FAILED: SimulationFrame direct translation write failed";
                return 0u;
            }
            const auto end = std::chrono::steady_clock::now();
            g_stage4.usdMilliseconds += std::chrono::duration<double, std::milli>(end - begin).count();
        }
        ++g_stage4.performedShifts;
    }
    readDynamicActorState(scene, g_stage4.dynamicImmediate);
    readStaticActorState(scene, g_stage4.staticImmediate);
    recordStep4Usd(g_stage4.cubeUsdImmediate, g_stage4.groundUsdImmediate, g_stage4.frameUsdImmediate);
    g_stage4.immediateRecorded = true;
    g_lastReport = "[OriginShift Step 4-B] direct operation applied";
    return 1u;
}

CARB_EXPORT uint32_t originShiftLabStep4CaptureNext()
{
    auto* scene = acquireScene();
    if (!scene || !g_stage4.immediateRecorded)
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: cannot capture next state";
        return 0u;
    }
    readDynamicActorState(scene, g_stage4.dynamicNext);
    readStaticActorState(scene, g_stage4.staticNext);
    recordStep4Usd(g_stage4.cubeUsdNext, g_stage4.groundUsdNext, g_stage4.frameUsdNext);
    g_stage4.nextRecorded = true;
    return 1u;
}

CARB_EXPORT uint32_t originShiftLabStep4CaptureSettled()
{
    auto* scene = acquireScene();
    if (!scene || !g_stage4.nextRecorded)
    {
        g_lastReport = "[OriginShift Step 4-B] FAILED: cannot capture settled state";
        return 0u;
    }
    readDynamicActorState(scene, g_stage4.dynamicSettled);
    readStaticActorState(scene, g_stage4.staticSettled);
    recordStep4Usd(g_stage4.cubeUsdSettled, g_stage4.groundUsdSettled, g_stage4.frameUsdSettled);
    g_stage4.complete = true;
    writeStage4Report("direct post-step settle");
    return 1u;
}

CARB_EXPORT void originShiftLabStop()
{
    stopReadOnlyProbe();
}

CARB_EXPORT void carbOnPluginStartup()
{
    startReadOnlyProbe();
}

CARB_EXPORT void carbOnPluginShutdown()
{
    stopReadOnlyProbe();
}
