# vcpkg has no pinocchio port. 4.0 is the series the toppra backend of tesseract_planning requires
# (find_package(pinocchio 4), #844): its RigidBodyDynamics evaluates the joint torques. The release
# archive, not GitHub's generated one, carries the jrl-cmakemodules submodule the build needs.
# The C++ library only: no Python interface, no collision (Coal), no tests, examples or docs.
vcpkg_download_distfile(ARCHIVE
    URLS "https://github.com/stack-of-tasks/pinocchio/releases/download/v4.0.0/pinocchio-4.0.0.tar.gz"
    FILENAME "pinocchio-4.0.0.tar.gz"
    SHA512 170a1c73c5a95c7ca355f9a0249e7cddbbf5bb234cb3e9cffa1248466dde889822e3431d68f21523c5726bb6ee6ec4ae3f799dd43b8089d11e6ea272c3d91769
)
vcpkg_extract_source_archive(SOURCE_PATH ARCHIVE "${ARCHIVE}")

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DBUILD_PYTHON_INTERFACE=OFF
        -DBUILD_TESTING=OFF
        -DBUILD_EXAMPLES=OFF
        -DBUILD_BENCHMARK=OFF
        -DBUILD_UTILS=OFF
        -DINSTALL_DOCUMENTATION=OFF
        -DBUILD_WITH_URDF_SUPPORT=ON
        -DBUILD_WITH_COLLISION_SUPPORT=OFF
        -DBUILD_WITH_OPENMP_SUPPORT=OFF
        -DGENERATE_PYTHON_STUBS=OFF
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH "lib/cmake/pinocchio" PACKAGE_NAME "pinocchio")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include" "${CURRENT_PACKAGES_DIR}/debug/share" "${CURRENT_PACKAGES_DIR}/share/doc")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
