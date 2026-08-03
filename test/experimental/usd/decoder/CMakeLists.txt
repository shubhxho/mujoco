# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

mujoco_test(usd_decoder_test ADDITIONAL_LINK_LIBRARIES
  usd
  usdGeom
  usdPhysics
  usdShade
  gf
  tf
  ar
  vt
  kind
  usd_test_utils
  mjcPhysics
  )

# The decoder is built as a plugin, so its sources are compiled into the test.
target_sources(usd_decoder_test PRIVATE
  ${mujoco_SOURCE_DIR}/plugin/usd_decoder/usd_decoder.cc
  ${mujoco_SOURCE_DIR}/plugin/usd_decoder/kinematic_tree.cc
  ${mujoco_SOURCE_DIR}/plugin/usd_decoder/material_parsing.cc
)
target_include_directories(usd_decoder_test PRIVATE
  ${mujoco_SOURCE_DIR}/plugin/usd_decoder
)
target_compile_options(usd_decoder_test PRIVATE
  -Wno-deprecated # pxr Tf lib uses deprecated header
)
