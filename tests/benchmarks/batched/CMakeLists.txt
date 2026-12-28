cmake_minimum_required(VERSION 3.20)
project(batched_benchmark LANGUAGES CXX)

find_package(Python 3.12 REQUIRED COMPONENTS Interpreter Development.Module Development.SABIModule)
execute_process(COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
                OUTPUT_VARIABLE nanobind_DIR OUTPUT_STRIP_TRAILING_WHITESPACE
                COMMAND_ERROR_IS_FATAL ANY)
find_package(nanobind CONFIG REQUIRED)
find_package(tesseract REQUIRED COMPONENTS kinematics environment collision)
find_package(tesseract_collision_coal REQUIRED COMPONENTS coal)
find_package(tesseract_planning REQUIRED COMPONENTS task_composer)
find_package(Taskflow CONFIG REQUIRED)

# A private benchmark module, using the same group object and libraries as the editable install.
nanobind_add_module(_batch_cpp STABLE_ABI NB_STATIC NOMINSIZE
  module.cpp kinematics.cpp transforms.cpp distance_fields.cpp contacts.cpp planning.cpp)
target_compile_features(_batch_cpp PRIVATE cxx_std_17)
target_include_directories(_batch_cpp PRIVATE ../../../src ../../../src/bindings)
target_link_libraries(_batch_cpp PRIVATE tesseract::kinematics tesseract::environment tesseract::geometry
  tesseract::collision tesseract::tesseract_collision_coal_coal Taskflow::Taskflow
  tesseract::task_composer)
