#[[
MIT License

Copyright (c) 2026 NUbots

This file is part of the NUbots codebase.
See https://github.com/NUbots/NUbots for further info.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
]]

# The walk's config and policy live in skill::Walk. If that module is in the build it copies them itself, and copying
# them here as well would give two rules for one file.
set(walk_data_files "")
if(NOT "skill::Walk" IN_LIST NUCLEAR_MODULES)
  set(walk_data_dir "${PROJECT_SOURCE_DIR}/${NUCLEAR_MODULE_DIR}/skill/Walk/data")
  file(
    GLOB_RECURSE files
    RELATIVE "${walk_data_dir}"
    "${walk_data_dir}/*"
  )
  foreach(file ${files})
    get_filename_component(folder "${file}" DIRECTORY)
    if(folder)
      list(APPEND walk_data_files "${walk_data_dir}/${file}:${folder}")
    else()
      list(APPEND walk_data_files "${walk_data_dir}/${file}")
    endif()
  endforeach()
endif()

# Build our NUClear module
nuclear_module(DATA_FILES ${walk_data_files})
