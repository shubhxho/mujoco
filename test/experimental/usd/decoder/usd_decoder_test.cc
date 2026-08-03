// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <mujoco/experimental/usd/mjcPhysics/collisionAPI.h>
#include <mujoco/experimental/usd/mjcPhysics/siteAPI.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"
#include <pxr/base/vt/value.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/common.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/cube.h>
#include <pxr/usd/usdGeom/sphere.h>
#include <pxr/usd/usdGeom/xform.h>
#include <pxr/usd/usdPhysics/collisionAPI.h>
#include <pxr/usd/usdPhysics/prismaticJoint.h>
#include <pxr/usd/usdPhysics/revoluteJoint.h>
#include <pxr/usd/usdPhysics/rigidBodyAPI.h>

// Defined in plugin/usd_decoder/usd_decoder.cc.
mjSpec* ParseStage(const pxr::UsdStageRefPtr stage);

namespace mujoco {
namespace usd {
namespace {

using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::StrEq;

using UsdDecoderTest = MujocoTest;

// Returns a stage whose default prim is an Xform at `root_path`.
pxr::UsdStageRefPtr MakeStage(const char* root_path) {
  pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
  auto root = pxr::UsdGeomXform::Define(stage, pxr::SdfPath(root_path));
  stage->SetDefaultPrim(root.GetPrim());
  return stage;
}

// Adds a rigid body Xform at `path` and returns its prim.
pxr::UsdPrim AddBody(const pxr::UsdStageRefPtr& stage, const char* path) {
  auto body = pxr::UsdGeomXform::Define(stage, pxr::SdfPath(path));
  pxr::UsdPhysicsRigidBodyAPI::Apply(body.GetPrim());
  return body.GetPrim();
}

TEST_F(UsdDecoderTest, ModelNameComesFromDefaultPrim) {
  pxr::UsdStageRefPtr stage = MakeStage("/unlimited_joint_limits");

  mjSpec* spec = ParseStage(stage);
  ASSERT_THAT(spec, NotNull());
  EXPECT_THAT(mjs_getString(spec->modelname), StrEq("unlimited_joint_limits"));
  mj_deleteSpec(spec);
}

TEST_F(UsdDecoderTest, SitePrimIsNotAlsoDecodedAsGeom) {
  pxr::UsdStageRefPtr stage = MakeStage("/model");
  AddBody(stage, "/model/body");
  auto sphere =
      pxr::UsdGeomSphere::Define(stage, pxr::SdfPath("/model/body/site"));
  pxr::MjcPhysicsSiteAPI::Apply(sphere.GetPrim());

  mjSpec* spec = ParseStage(stage);
  ASSERT_THAT(spec, NotNull());
  EXPECT_THAT(mjs_firstElement(spec, mjOBJ_SITE), NotNull());
  EXPECT_THAT(mjs_firstElement(spec, mjOBJ_GEOM), IsNull());
  mj_deleteSpec(spec);
}

TEST_F(UsdDecoderTest, UnauthoredJointLimitsDecodeAsUnlimited) {
  pxr::UsdStageRefPtr stage = MakeStage("/model");
  AddBody(stage, "/model/hinge_body");
  AddBody(stage, "/model/slide_body");

  auto hinge =
      pxr::UsdPhysicsRevoluteJoint::Define(stage, pxr::SdfPath("/model/hinge"));
  hinge.CreateBody1Rel().AddTarget(pxr::SdfPath("/model/hinge_body"));
  auto slide = pxr::UsdPhysicsPrismaticJoint::Define(
      stage, pxr::SdfPath("/model/slide"));
  slide.CreateBody1Rel().AddTarget(pxr::SdfPath("/model/slide_body"));

  mjSpec* spec = ParseStage(stage);
  ASSERT_THAT(spec, NotNull());
  mjsElement* element = mjs_firstElement(spec, mjOBJ_JOINT);
  ASSERT_THAT(element, NotNull());
  int njoint = 0;
  while (element != nullptr) {
    EXPECT_EQ(mjs_asJoint(element)->limited, mjLIMITED_AUTO);
    element = mjs_nextElement(spec, element);
    ++njoint;
  }
  EXPECT_EQ(njoint, 2);
  mj_deleteSpec(spec);
}

TEST_F(UsdDecoderTest, AuthoredJointLimitsDecodeAsLimited) {
  pxr::UsdStageRefPtr stage = MakeStage("/model");
  AddBody(stage, "/model/hinge_body");

  auto hinge =
      pxr::UsdPhysicsRevoluteJoint::Define(stage, pxr::SdfPath("/model/hinge"));
  hinge.CreateBody1Rel().AddTarget(pxr::SdfPath("/model/hinge_body"));
  hinge.CreateLowerLimitAttr(pxr::VtValue(-45.0f));
  hinge.CreateUpperLimitAttr(pxr::VtValue(45.0f));

  mjSpec* spec = ParseStage(stage);
  ASSERT_THAT(spec, NotNull());
  mjsJoint* joint = mjs_asJoint(mjs_firstElement(spec, mjOBJ_JOINT));
  ASSERT_THAT(joint, NotNull());
  EXPECT_EQ(joint->limited, mjLIMITED_TRUE);
  EXPECT_EQ(joint->range[0], -45);
  EXPECT_EQ(joint->range[1], 45);
  mj_deleteSpec(spec);
}

TEST_F(UsdDecoderTest, DisabledColliderKeepsCollisionMetadata) {
  pxr::UsdStageRefPtr stage = MakeStage("/model");
  AddBody(stage, "/model/body");
  auto cube = pxr::UsdGeomCube::Define(stage, pxr::SdfPath("/model/body/geom"));
  auto collision_api = pxr::UsdPhysicsCollisionAPI::Apply(cube.GetPrim());
  collision_api.CreateCollisionEnabledAttr(pxr::VtValue(false));
  auto mjc_collision_api = pxr::MjcPhysicsCollisionAPI::Apply(cube.GetPrim());
  mjc_collision_api.CreateGroupAttr(pxr::VtValue(2));

  mjSpec* spec = ParseStage(stage);
  ASSERT_THAT(spec, NotNull());
  mjsGeom* geom = mjs_asGeom(mjs_firstElement(spec, mjOBJ_GEOM));
  ASSERT_THAT(geom, NotNull());
  EXPECT_EQ(geom->contype, 0);
  EXPECT_EQ(geom->conaffinity, 0);
  EXPECT_EQ(geom->group, 2);
  mj_deleteSpec(spec);
}

}  // namespace
}  // namespace usd
}  // namespace mujoco
