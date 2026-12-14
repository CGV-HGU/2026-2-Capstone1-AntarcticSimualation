# Forward Camera and 10 m/s Drive Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Restore the mounted RGB camera's forward/up axes and raise only linear drive speed to 10 m/s.

**Architecture:** Keep the existing pure camera-basis helper and immutable configuration. Correct their expected values test-first; the Isaac runtime continues consuming both without structural changes.

**Tech Stack:** Python 3.12 local tests, pytest, OpenUSD/Isaac Sim 5.1 runtime.

## Global Constraints

- Camera optical forward (`-Z`) maps to chassis `+X`.
- Camera image up (`+Y`) maps to chassis `+Z`.
- Linear speed is `10.0 m/s`; angular speed remains `45.0 deg/s`.

---

### Task 1: Camera basis and drive speed

**Files:**
- Modify: `tests/test_camera_mount.py`
- Modify: `tests/test_config.py`
- Modify: `scripts/camera_mount.py`
- Modify: `scripts/config.py`
- Modify: `README.md`

**Interfaces:**
- Consumes: `forward_camera_rotation_matrix()` and `DEFAULT_CONFIG`.
- Produces: corrected camera basis and `linear_speed == 10.0`.

- [ ] **Step 1: Change tests to require optical `-Z -> +X`, image `+Y -> +Z`, linear 10, angular 45.**
- [ ] **Step 2: Run focused tests; expect failures for the old basis and speed 1.0.**
- [ ] **Step 3: Restore the forward/up matrix and set only `linear_speed` to `10.0`.**
- [ ] **Step 4: Update README control values.**
- [ ] **Step 5: Run focused and full tests; expect all tests to pass.**
