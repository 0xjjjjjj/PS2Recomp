# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-src"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-build"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/tmp"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/src/rabbitizer-populate-stamp"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/src"
  "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/src/rabbitizer-populate-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/src/rabbitizer-populate-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/j/git/halogen/vendor/PS2Recomp/build-recomp/_deps/rabbitizer-subbuild/rabbitizer-populate-prefix/src/rabbitizer-populate-stamp${cfgdir}") # cfgdir has leading slash
endif()
