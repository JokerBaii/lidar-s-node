#include <map>
#include <stdexcept>
#include <vector>

#include "mapping_runtime_pkg/boundary_witness/boundary_witness_mesh.hpp"
#include "gtest/gtest.h"

namespace bw = mapping_runtime::boundary_witness;

namespace
{

bw::StepState step3d(
  double cx,
  double cy,
  double cz,
  double hx,
  double hy,
  double hz,
  double resource,
  double safety)
{
  return bw::StepState{
    bw::Vec3{cx, cy, cz},
    bw::Vec3{hx, hy, hz},
    resource,
    safety};
}

}  // namespace

TEST(EdgeNodeTest, RejectsCandidateLengthMismatch)
{
  bw::EdgeNode edge(0, "edge", 2);
  const auto short_plan = bw::makeSingleStepPlan(
    0,
    "short",
    step3d(0.0, 0.0, 0.0, 0.2, 0.2, 0.2, 0.1, 0.5),
    0.0);

  EXPECT_THROW(edge.addCandidate(short_plan), std::invalid_argument);
}

TEST(EdgeNodeTest, RejectsInvalidHorizonAndMissingPlan)
{
  EXPECT_THROW(bw::EdgeNode(0, "bad-edge", -1), std::invalid_argument);

  bw::EdgeNode edge(0, "edge", 1);
  edge.addCandidate(
    bw::makeSingleStepPlan(3, "only", step3d(0.0, 0.0, 0.0, 0.2, 0.2, 0.2, 0.1, 0.5), 0.0));

  EXPECT_THROW(edge.buildSoundSketch(99, 0.01, 0.01), std::runtime_error);
  EXPECT_THROW(edge.buildExactWitness(99), std::runtime_error);
  EXPECT_THROW(edge.boundarySizeForPlan(99), std::runtime_error);
}

TEST(EdgeNodeTest, RejectsNegative3DHalfExtent)
{
  bw::EdgeNode edge(0, "edge", 1);
  const auto invalid_plan = bw::makeSingleStepPlan(
    0,
    "invalid-box",
    step3d(0.0, 0.0, 0.0, 0.1, -0.1, 0.1, 0.1, 0.5),
    0.0);

  EXPECT_THROW(edge.addCandidate(invalid_plan), std::invalid_argument);
}

TEST(EdgeNodeTest, BuildsCertified3DSketch)
{
  bw::EdgeNode edge(0, "edge", 1);
  edge.addCandidate(
    bw::makeSingleStepPlan(3, "box", step3d(1.0, 2.0, 3.0, 0.5, 0.25, 0.75, 0.4, 0.8), 0.0));

  const auto sketch = edge.buildSoundSketch(3, 0.1, 0.05);

  ASSERT_EQ(sketch.boundary_boxes.size(), 1U);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].lo.x, 0.4);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].lo.y, 1.65);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].lo.z, 2.15);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].hi.x, 1.6);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].hi.y, 2.35);
  EXPECT_DOUBLE_EQ(sketch.boundary_boxes[0].hi.z, 3.85);
  EXPECT_DOUBLE_EQ(sketch.resource_lo_hi[0].lo, 0.35);
  EXPECT_DOUBLE_EQ(sketch.resource_lo_hi[0].hi, 0.45);
  EXPECT_DOUBLE_EQ(sketch.safety_lb[0], 0.75);
}

TEST(PlanUtilsTest, Builds3DAndLegacyPlans)
{
  const auto plan3d = bw::makePlan(
    7,
    "scan-boxes",
    std::vector<bw::Vec3>{{1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}},
    std::vector<bw::Vec3>{{0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}},
    std::vector<double>{0.2, 0.3},
    std::vector<double>{0.8, 0.9},
    1.5);

  ASSERT_EQ(plan3d.steps.size(), 2U);
  EXPECT_DOUBLE_EQ(plan3d.steps[1].center.z, 6.0);
  EXPECT_DOUBLE_EQ(plan3d.steps[1].half_extent.y, 0.5);

  const auto legacy_plan = bw::makePlan(
    8,
    "legacy-x",
    std::vector<double>{2.0},
    std::vector<double>{0.25},
    std::vector<double>{0.1},
    std::vector<double>{0.7},
    0.0);

  ASSERT_EQ(legacy_plan.steps.size(), 1U);
  EXPECT_DOUBLE_EQ(legacy_plan.steps[0].center.x, 2.0);
  EXPECT_DOUBLE_EQ(legacy_plan.steps[0].center.y, 0.0);
  EXPECT_DOUBLE_EQ(legacy_plan.steps[0].half_extent.x, 0.25);
  EXPECT_DOUBLE_EQ(legacy_plan.steps[0].half_extent.z, 0.0);
}

TEST(CloudCoordinatorTest, DetectsResourceConflictAndExactificationFrontier)
{
  bw::WitnessSketch sketch_a;
  sketch_a.edge_id = 10;
  sketch_a.horizon = 1;
  sketch_a.boundary_boxes = {{{-5.0, -1.0, -1.0}, {-4.0, 1.0, 1.0}}};
  sketch_a.resource_lo_hi = {{0.0, 0.7}};
  sketch_a.safety_lb = {0.8};

  bw::WitnessSketch sketch_b;
  sketch_b.edge_id = 20;
  sketch_b.horizon = 1;
  sketch_b.boundary_boxes = {{{4.0, -1.0, -1.0}, {5.0, 1.0, 1.0}}};
  sketch_b.resource_lo_hi = {{0.0, 0.6}};
  sketch_b.safety_lb = {0.8};

  const bw::CloudCoordinator coordinator(1.0, 0.1);
  const auto conflicts = coordinator.detectConflicts({sketch_a, sketch_b});

  ASSERT_EQ(conflicts.size(), 1U);
  EXPECT_EQ(conflicts[0].edge_a, 10);
  EXPECT_EQ(conflicts[0].edge_b, 20);
  EXPECT_EQ(conflicts[0].risky_steps, std::vector<int>{0});

  const auto frontier = coordinator.exactificationFrontier(conflicts);
  EXPECT_EQ(frontier.count(10), 1U);
  EXPECT_EQ(frontier.count(20), 1U);
}

TEST(CloudCoordinatorTest, Uses3DSeparationForBoundaryOverlap)
{
  bw::WitnessSketch sketch_a;
  sketch_a.edge_id = 10;
  sketch_a.horizon = 1;
  sketch_a.boundary_boxes = {{{0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}}};
  sketch_a.resource_lo_hi = {{0.0, 0.1}};
  sketch_a.safety_lb = {0.05};

  bw::WitnessSketch sketch_b;
  sketch_b.edge_id = 20;
  sketch_b.horizon = 1;
  sketch_b.boundary_boxes = {{{0.25, 0.25, 2.0}, {1.25, 1.25, 3.0}}};
  sketch_b.resource_lo_hi = {{0.0, 0.1}};
  sketch_b.safety_lb = {0.8};

  const bw::CloudCoordinator coordinator(1.0, 0.1);
  EXPECT_TRUE(coordinator.detectConflicts({sketch_a, sketch_b}).empty());

  sketch_b.boundary_boxes = {{{0.25, 0.25, 0.5}, {1.25, 1.25, 1.5}}};
  const auto conflicts = coordinator.detectConflicts({sketch_a, sketch_b});
  ASSERT_EQ(conflicts.size(), 1U);
  EXPECT_EQ(conflicts[0].risky_steps, std::vector<int>{0});
}

TEST(CloudCoordinatorTest, SynthesizesFromReturnedExactWitnesses)
{
  bw::EdgeNode edge_a(0, "edge-a", 1);
  edge_a.addCandidate(
    bw::makeSingleStepPlan(0, "observed", step3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.5), 0.0));
  edge_a.addCandidate(
    bw::makeSingleStepPlan(
      1, "separator", step3d(-3.0, 0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.5), 0.1));

  bw::EdgeNode edge_b(1, "edge-b", 1);
  edge_b.addCandidate(
    bw::makeSingleStepPlan(0, "observed", step3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.5), 0.0));
  edge_b.addCandidate(
    bw::makeSingleStepPlan(
      1, "separator", step3d(3.0, 0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.5), 0.1));

  const std::vector<bw::EdgeNode> edges{edge_a, edge_b};
  const std::map<int, int> default_plan{{0, 0}, {1, 0}};
  const std::vector<bw::ConflictCertificate> certificates{{0, 1, {0}, "test conflict"}};
  const bw::CloudCoordinator coordinator(1.0, 0.1);

  std::map<int, std::vector<bw::ExactWitness>> default_only_exacts{
    {0, {edge_a.buildExactWitness(0)}},
    {1, {edge_b.buildExactWitness(0)}}};
  const auto default_only_policy =
    coordinator.synthesize(edges, certificates, default_only_exacts, default_plan);
  EXPECT_FALSE(default_only_policy.feasible);

  std::map<int, std::vector<bw::ExactWitness>> conflicting_exacts{
    {0, {edge_a.buildExactWitness(0), edge_a.buildExactWitness(1)}},
    {1, {edge_b.buildExactWitness(0), edge_b.buildExactWitness(1)}}};
  conflicting_exacts[0][1].steps = {step3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.5)};
  conflicting_exacts[1][1].steps = {step3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.5)};
  const auto conflicting_policy =
    coordinator.synthesize(edges, certificates, conflicting_exacts, default_plan);
  EXPECT_FALSE(conflicting_policy.feasible);

  std::map<int, std::vector<bw::ExactWitness>> full_exacts{
    {0, {edge_a.buildExactWitness(0), edge_a.buildExactWitness(1)}},
    {1, {edge_b.buildExactWitness(0), edge_b.buildExactWitness(1)}}};
  const auto policy = coordinator.synthesize(edges, certificates, full_exacts, default_plan);

  ASSERT_TRUE(policy.feasible);
  EXPECT_EQ(policy.exact_messages, 2);

  int separator_assignments = 0;
  for (const auto & assignment : policy.assignments) {
    if (assignment.assigned_plan_id == 1) {
      ++separator_assignments;
    }
  }
  EXPECT_EQ(separator_assignments, 1);
}
