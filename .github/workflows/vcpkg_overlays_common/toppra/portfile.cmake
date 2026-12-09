# toppra has no vcpkg port. 0.6.11 (a11a93b6) is the release conda-forge ships as libtoppra and the
# toppra backend of tesseract_planning (#830) is built against; it is not tagged upstream, so the
# port fetches the commit. The C++ library only: no Python bindings, no Pinocchio, no tests.
vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO hungpham2511/toppra
    REF a11a93b6a1f2895a2576deb5dd72721669803f7f
    SHA512 fabc5fe8002b92f825488f47b67f1965a6e88cb1af2f60bc4868bb10f5622ffa3bf6f80ea5b031110730b8f4645bdb87f58939b6ea886d05350625fd311ddccf
    HEAD_REF develop
)

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}/cpp"
    OPTIONS
        -DBUILD_TESTING=OFF
        -DPYTHON_BINDINGS=OFF
        -DBUILD_WITH_PINOCCHIO=OFF
        -DBUILD_WITH_qpOASES=OFF
        -DBUILD_WITH_GLPK=OFF
        -DOPT_MSGPACK=OFF
)

vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH "lib/cmake/toppra" PACKAGE_NAME "toppra")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include" "${CURRENT_PACKAGES_DIR}/debug/share")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
