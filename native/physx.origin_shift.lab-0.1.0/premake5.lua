-- Build recipe adapted from Isaac Sim v5.1.0 native-plugin examples.
-- Stage 2 is strictly read-only: it obtains and inspects PxScene only.
local ext = get_current_extension_info()
project_ext(ext)
project_ext_plugin(ext, "physx.origin_shift.lab.plugin")
-- Keep the plugin in the extension's bin directory.  This is also the
-- standard Isaac Sim extension configuration that supplies Kit/USD rpaths.
targetdir(ext.bin_dir)

add_files("source", "plugins/physx.origin_shift.lab")
include_physx()
includedirs {
    "%{root}/source/extensions/isaacsim.core.includes/include",
    "%{root}/_build/target-deps/usd/%{cfg.buildcfg}/include",
    "%{target_deps}/omni_physics/%{config}/include",
}
libdirs {
    "%{root}/_build/target-deps/usd/%{cfg.buildcfg}/lib",
}
-- add_usd() supplies the core closure; these two are not part of its default
-- set but are required by the explicit PhysicsScene schema and StageCache
-- references used by this native lab.
add_usd({ "usdPhysics", "usdUtils" })
filter { "system:linux" }
disablewarnings { "error=pragmas" }
filter {}
