# CMake generated Testfile for 
# Source directory: /Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project
# Build directory: /Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/build/Project
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test([=[frozen_storm_mesh_tests]=] "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/build/Project/frozen_storm_mesh_tests")
set_tests_properties([=[frozen_storm_mesh_tests]=] PROPERTIES  _BACKTRACE_TRIPLES "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;132;add_test;/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;0;")
add_test([=[frozen_storm_solver_tests]=] "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/build/Project/frozen_storm_solver_tests")
set_tests_properties([=[frozen_storm_solver_tests]=] PROPERTIES  _BACKTRACE_TRIPLES "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;147;add_test;/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;0;")
add_test([=[frozen_storm_asset_tests]=] "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/build/Project/frozen_storm_asset_tests")
set_tests_properties([=[frozen_storm_asset_tests]=] PROPERTIES  _BACKTRACE_TRIPLES "/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;168;add_test;/Users/mahanahmadvand/Desktop/Frozen-Storm-Projective-Dynamics/Project/CMakeLists.txt;0;")
subdirs("../_deps/polyscope-build")
