#include "boundary_witness_mesh/boundary_witness_mesh.hpp"

#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <vector>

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
