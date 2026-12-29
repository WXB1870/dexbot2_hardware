set_project("soem_shm_control_rt")
add_rules("mode.debug", "mode.release")
set_languages("cxx17")
local root = path.absolute("../..", os.scriptdir())
local prefix = os.getenv("CONDA_PREFIX") or "/home/mobilebot/miniconda3/envs/mujoco"
set_targetdir(path.join(os.scriptdir(), "build_rt/bin"))
set_objectdir(path.join(os.scriptdir(), "build_rt/obj"))
target("shm_soem")
    set_kind("static")
    add_files(path.join(root, "SOEM/soem/*.c"))
    add_files(path.join(root, "SOEM/osal/linux/*.c"), path.join(root, "SOEM/oshw/linux/*.c"))
    add_includedirs(path.join(root, "SOEM/soem"), path.join(root, "SOEM/osal"),
                    path.join(root, "SOEM/osal/linux"), path.join(root, "SOEM/oshw/linux"), {public = true})
    add_defines("SOEM_STATIC", {public = true})
target("shm_soem_gain_probe")
    set_kind("static")
    add_files(path.join(root, "SOEM/soem/*.c"))
    add_files(path.join(root, "SOEM/osal/linux/*.c"), path.join(root, "SOEM/oshw/linux/*.c"))
    add_includedirs(path.join(root, "SOEM/soem"), path.join(root, "SOEM/osal"),
                    path.join(root, "SOEM/osal/linux"), path.join(root, "SOEM/oshw/linux"), {public = true})
    add_defines("SOEM_STATIC", "SOEM_GAIN_PROBE_THREAD_SAFE", "SOEM_PROCESSDATA_DIAG", {public = true})
-- 2026-09-18: the arm-CSP candidate was validated on hardware (14 arm axes,
-- TiHu T1..T4, remote GUI), so the production RT now builds the same paths and
-- links the same concurrency-protected SOEM. robot_rt_shm_legacy_soft keeps the
-- previous software-impedance build for rollback.
target("robot_rt_shm")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_CSP_ALL_SWITCH_PROBE", "ARM_CSP_MBX_SLICED_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_legacy_soft")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_vendor_compare")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_CSP_ALL_SWITCH_PROBE", "ARM_CSP_MBX_SLICED_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_arm_diag")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_gain_echo")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_GAIN_OP_ECHO_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_l1_csp_test")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_CSP_L1_SWITCH_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_arm_csp_test")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_CSP_ALL_SWITCH_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("robot_rt_shm_arm_csp_reset_warn_test")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "ARM_CSP_ALL_SWITCH_PROBE",
                "ARM_CSP_RESET_WARN_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
-- Option B1: same 14-axis CSP switch, but the CoE transfers run in the PDO
-- thread one datagram per cycle instead of blocking on the command thread.
-- Links the diag SOEM build for the rx counters and flight recorder; it no
-- longer depends on that build's cross-thread protection.
target("robot_rt_shm_arm_csp_sliced_test")
    set_kind("binary")
    set_optimize("faster")
    add_deps("shm_soem_gain_probe")
    add_files("robot_rt_shm.cpp")
    add_includedirs(path.join(prefix, "include"), path.join(prefix, "include/eigen3"))
    add_linkdirs(path.join(prefix, "lib"))
    add_rpathdirs(path.join(prefix, "lib"))
    add_defines("BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS", "BOOST_MPL_LIMIT_LIST_SIZE=40",
                "BOOST_MPL_LIMIT_VECTOR_SIZE=40", "BOOST_VARIANT_LIMIT_TYPES=40",
                "ARM_CSP_ALL_SWITCH_PROBE", "ARM_CSP_MBX_SLICED_PROBE")
    add_links("pinocchio_parsers", "pinocchio_default", "pthread", "rt", "m")
target("arm_gain_access_probe")
    set_kind("binary")
    add_deps("shm_soem")
    add_files("probe_arm_gain_access.c")
