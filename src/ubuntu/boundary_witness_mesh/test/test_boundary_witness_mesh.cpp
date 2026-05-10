#include <map>
#include <stdexcept>
#include <vector>

#include "boundary_witness_mesh/boundary_witness_mesh.hpp"
#include "gtest/gtest.h"

namespace bw = boundary_witness_mesh;

TEST(EdgeNodeTest, RejectsCandidateLengthMismatch)
{
  bw::EdgeNode edge(0, "edge", 2);
  const auto short_plan = bw::makeSingleStepPlan(
    0,
    "short",
    bw::StepState{0.0, 0.2, 0.1, 0.5},
    0.0);

  EXPECT_THROW(edge.addCandidate(short_plan), std::invalid_argument);
}

TEST(EdgeNodeTest, RejectsInvalidHorizonAndMissingPlan)
{
  EXPECT_THROW(bw::EdgeNode(0, "bad-edge", -1), std::invalid_argument);

  bw::EdgeNode edge(0, "edge", 1);
  edge.addCandidate(
    bw::makeSingleStepPlan(3, "only", bw::StepState{0.0, 0.2, 0.1, 0.5}, 0.0));

  EXPECT_THROW(edge.buildSoundSketch(99, 0.01, 0.01), std::runtime_error);
  EXPECT_THROW(edge.buildExactWitness(99), std::runtime_error);
  EXPECT_THROW(edge.boundaryWidthForPlan(99), std::runtime_error);
}

TEST(CloudCoordinatorTest, DetectsResourceConflictAndExactificationFrontier)
{
  bw::WitnessSketch sketch_a;
  sketch_a.edge_id = 10;
  sketch_a.horizon = 1;
  sketch_a.boundary_lo_hi = {{-5.0, -4.0}};
  sketch_a.resource_lo_hi = {{0.0, 0.7}};
  sketch_a.safety_lb = {0.8};

  bw::WitnessSketch sketch_b;
  sketch_b.edge_id = 20;
  sketch_b.horizon = 1;
  sketch_b.boundary_lo_hi = {{4.0, 5.0}};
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

TEST(CloudCoordinatorTest, SynthesizesFromReturnedExactWitnesses)
{
  bw::EdgeNode edge_a(0, "edge-a", 1);
  edge_a.addCandidate(
    bw::makeSingleStepPlan(0, "observed", bw::StepState{0.0, 1.0, 0.1, 0.5}, 0.0));
  edge_a.addCandidate(
    bw::makeSingleStepPlan(1, "separator", bw::StepState{-3.0, 0.1, 0.1, 0.5}, 0.1));

  bw::EdgeNode edge_b(1, "edge-b", 1);
  edge_b.addCandidate(
    bw::makeSingleStepPlan(0, "observed", bw::StepState{0.0, 1.0, 0.1, 0.5}, 0.0));
  edge_b.addCandidate(
    bw::makeSingleStepPlan(1, "separator", bw::StepState{3.0, 0.1, 0.1, 0.5}, 0.1));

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
  conflicting_exacts[0][1].steps = {bw::StepState{0.0, 1.0, 0.1, 0.5}};
  conflicting_exacts[1][1].steps = {bw::StepState{0.0, 1.0, 0.1, 0.5}};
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
