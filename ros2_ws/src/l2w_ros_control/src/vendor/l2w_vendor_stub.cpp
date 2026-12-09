/*
 * Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *   http://www.apache.org/licenses/LICENSE-2.0
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file l2w_vendor_stub.cpp
 * @brief Default backend: no vendor SDK compiled in.
 *
 * The bridge keeps running (and the node keeps publishing status) but reports
 * `backend_unavailable` / `valid=false` instead of pretending to talk to a
 * robot. This is the ONNX Runtime precedent: a missing optional dependency
 * must never break the build or fabricate an input.
 */
#include "l2w_ros_control/l2w_sdk.hpp"

namespace l2w_ros_control
{

bool vendorSdkCompiled()
{
  return false;
}

std::unique_ptr<L2Sdk> makeVendorL2Sdk()
{
  return nullptr;
}

}  // namespace l2w_ros_control
