# Build the float OCP solver and its generic BLASFEO kernels from the patched snapshots.
# All extraction stays in the build tree, also when cross-compiling.
function(rss_build_single_precision)
    set(root "${CMAKE_CURRENT_BINARY_DIR}/rss_native")
    foreach(package IN ITEMS hpipm blasfeo)
        set(archive "${RSS_NATIVE_DEPENDENCY_DIR}/source/${package}.tar.gz")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${archive}")
        file(SHA256 "${archive}" digest)
        set(stamp "${root}/${package}/archive.sha256")
        set(previous "")
        if(EXISTS "${stamp}")
            file(READ "${stamp}" previous)
        endif()
        if(NOT previous STREQUAL digest)
            file(ARCHIVE_EXTRACT INPUT "${archive}" DESTINATION "${root}")
            file(WRITE "${stamp}" "${digest}")
        endif()
    endforeach()
    set(TARGET GENERIC)
    set(TARGET2 PHANTOM)
    set(LA HIGH_PERFORMANCE)
    set(MF PANELMAJ)
    set(EXT_DEP OFF)
    set(EXT_DEP_MALLOC OFF)
    set(BLAS_API OFF)
    set(FORTRAN_BLAS_API OFF)
    configure_file("${root}/blasfeo/blasfeo_target.h.in"
                   "${root}/blasfeo/include/blasfeo_target.h" @ONLY)

    # BLASFEO's generic scolex_lib must stride the packed source matrix,
    # not its contiguous destination vector. Match dcolex_lib for all four
    # panel entries and the tail. Keep the archived source unchanged.
    set(aux "${root}/blasfeo/auxiliary/s_aux_lib4.c")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${aux}")
    file(READ "${aux}" source)
    string(FIND "${source}" "void scolex_lib(" first)
    string(FIND "${source}" "void scolin_lib(" last)
    if(first LESS 0 OR last LESS_EQUAL first)
        message(FATAL_ERROR "Cannot locate BLASFEO scolex_lib in ${aux}")
    endif()
    math(EXPR length "${last} - ${first}")
    string(SUBSTRING "${source}" ${first} ${length} original)
    set(fixed "${original}")
    foreach(i IN ITEMS 0 1 2 3 ll)
        set(old "x[jj*sdd+${i}] = pD[jj+${i}];")
        set(new "x[jj+${i}] = pD[jj*sdd+${i}];")
        string(REPLACE "${old}" "${new}" fixed "${fixed}")
        string(FIND "${fixed}" "${new}" match)
        if(match LESS 0)
            message(FATAL_ERROR "Unexpected BLASFEO scolex_lib implementation in ${aux}")
        endif()
    endforeach()
    string(REPLACE "${original}" "${fixed}" source "${source}")
    file(CONFIGURE OUTPUT "${root}/s_aux_lib4.c" CONTENT "@source@" @ONLY)

    set(hpipm_sources
        auxiliary/aux_mem.c
        auxiliary/aux_string.c
        ipm_core/s_core_qp_ipm.c
        ipm_core/s_core_qp_ipm_aux.c
        ocp_qp/s_ocp_qcqp.c
        ocp_qp/s_ocp_qcqp_dim.c
        ocp_qp/s_ocp_qcqp_ipm.c
        ocp_qp/s_ocp_qcqp_res.c
        ocp_qp/s_ocp_qcqp_sol.c
        ocp_qp/s_ocp_qp.c
        ocp_qp/s_ocp_qp_dim.c
        ocp_qp/s_ocp_qp_ipm.c
        ocp_qp/s_ocp_qp_kkt.c
        ocp_qp/s_ocp_qp_res.c
        ocp_qp/s_ocp_qp_sol.c)
    set(blasfeo_sources
        auxiliary/s_aux_ref.c
        blasfeo_hp_pm/s_blas1_lib4.c
        blasfeo_hp_pm/s_blas2_diag_lib.c
        blasfeo_hp_pm/s_blas2_lib4.c
        blasfeo_hp_pm/s_blas3_diag_lib4.c
        blasfeo_hp_pm/s_blas3_lib4.c
        blasfeo_hp_pm/s_lapack_lib4.c
        blasfeo_ref/s_blas2_ref.c
        blasfeo_ref/s_blas3_diag_ref.c
        blasfeo_ref/s_blas3_ref.c
        blasfeo_ref/s_lapack_ref.c
        kernel/generic/kernel_align_generic.c
        kernel/generic/kernel_sgecp_lib4.c
        kernel/generic/kernel_sgemm_4x4_lib4.c
        kernel/generic/kernel_sgemm_diag_lib4.c
        kernel/generic/kernel_sgemv_4_lib4.c
        kernel/generic/kernel_sgetr_lib4.c
        kernel/generic/kernel_sgetrf_pivot_lib4.c
        kernel/generic/kernel_spack_lib4.c
        kernel/generic/kernel_ssymv_4_lib4.c)
    list(TRANSFORM hpipm_sources PREPEND "${root}/hpipm/")
    list(TRANSFORM blasfeo_sources PREPEND "${root}/blasfeo/")
    add_library(rss_single_precision STATIC ${hpipm_sources} ${blasfeo_sources}
        "${root}/s_aux_lib4.c")
    target_include_directories(rss_single_precision PUBLIC
        "${root}/hpipm/include" "${root}/blasfeo/include")
    target_compile_features(rss_single_precision PRIVATE c_std_99)
    target_compile_definitions(rss_single_precision PUBLIC TARGET_GENERIC USE_C99_MATH
        PRIVATE BLASFEO_REF_API EXTERNAL_BLAS_NONE K_MAX_STACK=300)
    # C99 type-generic math keeps sqrt(float) on the platform single-precision path.
    # Scope these flags to C sources so C++ callers retain normal literal semantics.
    target_compile_options(rss_single_precision PRIVATE
        -include tgmath.h -O2 -fno-math-errno -ffunction-sections -fdata-sections -fsingle-precision-constant)
    target_link_libraries(rss_single_precision PUBLIC m)
endfunction()
rss_build_single_precision()
