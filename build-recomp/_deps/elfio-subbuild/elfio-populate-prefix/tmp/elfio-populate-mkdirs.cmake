# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-src"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-build"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/tmp"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/src/elfio-populate-stamp"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/src"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/src/elfio-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/src/elfio-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/elfio-subbuild/elfio-populate-prefix/src/elfio-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
