#include "cloud_fusion_pkg/boundary_witness_mesh.hpp"

#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <vector>

namespace bw = cloud_fusion_pkg::boundary_witness;

namespace
{

void printSketch(const bw::WitnessSketch & sketch)
{
  std::cout << "Edge " << sketch.edge_id << " sketch(plan=" << sketch.chosen_plan_id
            << ", epsB=" << sketch.certified_eps_boundary
            << ", epsR=" << sketch.certified_eps_resource << ")\n";
  for (int k = 0; k < sketch.horizon; ++k) {
    std::cout << "  t=" << k
              << " boundary=[" << std::fixed << std::setprecision(2)
              << sketch.boundary_lo_hi[k].lo << "," << sketch.boundary_lo_hi[k].hi << "]"
              << " resource=[" << sketch.resource_lo_hi[k].lo << ","
              << sketch.resource_lo_hi[k].hi << "]"
              << " safety_lb=" << sketch.safety_lb[k] << "\n";
  }
}

void addDemoPlans(bw::EdgeNode & e0, bw::EdgeNode & e1, bw::EdgeNode & e2)
{
  e0.addCandidate(
    bw::makePlan(
      0, "wide-fast",
      {1.1, 1.6, 2.2, 2.8, 3.3, 3.8},
      {0.65, 0.65, 0.70, 0.70, 0.65, 0.60},
      {0.55, 0.60, 0.65, 0.70, 0.65, 0.55},
      {0.30, 0.24, 0.18, 0.16, 0.20, 0.28}, 1.0));
  e0.addCandidate(
    bw::makePlan(
      1, "narrow-safe",
      {0.9, 1.3, 1.7, 2.1, 2.5, 2.9},
      {0.35, 0.35, 0.40, 0.40, 0.35, 0.35},
      {0.35, 0.38, 0.40, 0.43, 0.40, 0.36},
      {0.48, 0.44, 0.40, 0.38, 0.40, 0.46}, 1.6));
  e0.addCandidate(
    bw::makePlan(
      2, "delayed-shift",
      {0.7, 1.0, 1.3, 1.7, 2.1, 2.6},
      {0.42, 0.42, 0.45, 0.45, 0.42, 0.42},
      {0.25, 0.25, 0.30, 0.35, 0.38, 0.40},
      {0.52, 0.50, 0.46, 0.42, 0.40, 0.39}, 1.3));

  e1.addCandidate(
    bw::makePlan(
      0, "wide-fast",
      {1.8, 2.3, 2.8, 3.2, 3.6, 4.0},
      {0.68, 0.68, 0.72, 0.72, 0.68, 0.64},
      {0.52, 0.60, 0.66, 0.70, 0.66, 0.58},
      {0.28, 0.22, 0.16, 0.14, 0.18, 0.24}, 1.0));
  e1.addCandidate(
    bw::makePlan(
      1, "narrow-safe",
      {2.2, 2.6, 3.0, 3.4, 3.8, 4.2},
      {0.34, 0.34, 0.38, 0.38, 0.34, 0.34},
      {0.30, 0.34, 0.38, 0.42, 0.40, 0.36},
      {0.54, 0.50, 0.46, 0.42, 0.40, 0.38}, 1.5));
  e1.addCandidate(
    bw::makePlan(
      2, "delayed-shift",
      {2.5, 2.8, 3.0, 3.2, 3.5, 3.8},
      {0.40, 0.40, 0.42, 0.42, 0.40, 0.40},
      {0.22, 0.25, 0.28, 0.33, 0.35, 0.38},
      {0.55, 0.52, 0.50, 0.46, 0.44, 0.42}, 1.2));

  e2.addCandidate(
    bw::makePlan(
      0, "wide-fast",
      {3.0, 3.4, 3.8, 4.2, 4.6, 5.0},
      {0.70, 0.70, 0.70, 0.68, 0.65, 0.60},
      {0.50, 0.56, 0.62, 0.68, 0.64, 0.58},
      {0.33, 0.28, 0.22, 0.18, 0.20, 0.24}, 1.0));
  e2.addCandidate(
    bw::makePlan(
      1, "narrow-safe",
      {3.4, 3.8, 4.2, 4.6, 5.0, 5.4},
      {0.32, 0.32, 0.35, 0.35, 0.32, 0.32},
      {0.26, 0.30, 0.34, 0.36, 0.34, 0.30},
      {0.60, 0.56, 0.52, 0.48, 0.46, 0.44}, 1.4));
  e2.addCandidate(
    bw::makePlan(
      2, "delayed-shift",
      {4.8, 5.1, 5.4, 5.7, 6.0, 6.3},
      {0.34, 0.34, 0.34, 0.32, 0.32, 0.30},
      {0.14, 0.16, 0.20, 0.22, 0.24, 0.28},
      {0.72, 0.70, 0.68, 0.64, 0.60, 0.58}, 1.15));
}

}  // namespace

int main()
{
  const int horizon = 6;
  const double eps_boundary = 0.25;
  const double eps_resource = 0.08;

  bw::EdgeNode e0(0, "edge-A", horizon);
  bw::EdgeNode e1(1, "edge-B", horizon);
  bw::EdgeNode e2(2, "edge-C", horizon);
  addDemoPlans(e0, e1, e2);

  std::vector<bw::EdgeNode> edges = {e0, e1, e2};
  std::map<int, int> default_plan = {{0, 0}, {1, 0}, {2, 2}};

  std::cout << "=== Boundary Witness Mesh v3 ===\n";
  std::cout << "Local-first phase: each edge sends only a SOUND sketch of its preferred "
    "future boundary.\n\n";

  std::vector<bw::WitnessSketch> sketches;
  for (const auto & edge : edges) {
    sketches.push_back(edge.buildSoundSketch(default_plan[edge.id()], eps_boundary, eps_resource));
    printSketch(sketches.back());
  }

  bw::CloudCoordinator cloud(/*shared_capacity=*/ 1.10, /*min_gap=*/ 0.08);
  auto conflicts = cloud.detectConflicts(sketches);

  std::cout << "\n=== Cloud sketch-only conflict scan ===\n";
  if (conflicts.empty()) {
    std::cout << "No potential conflicts from sketches. No exactification needed.\n";
    return 0;
  }

  for (const auto & cert : conflicts) {
    std::cout << "Conflict cert: edge " << cert.edge_a << " vs edge " << cert.edge_b
              << " at steps [" << bw::joinInts(cert.risky_steps) << "] because "
              << cert.reason << "\n";
  }

  const auto frontier = cloud.exactificationFrontier(conflicts);
  std::cout << "\nEdges in exactification frontier: ";
  for (int id : frontier) {
    std::cout << id << " ";
  }
  std::cout << "\n";

  std::map<int, bw::ExactWitness> exacts;
  for (int edge_id : frontier) {
    for (const auto & edge : edges) {
      if (edge.id() == edge_id) {
        exacts[edge_id] = edge.buildExactWitness(default_plan[edge_id]);
      }
    }
  }

  const auto policy = cloud.synthesize(edges, conflicts, exacts, default_plan);

  std::cout << "\n=== Global separator synthesis ===\n";
  if (!policy.feasible) {
    std::cout << "No feasible separator policy found.\n";
    return 0;
  }

  std::cout << "Feasible separator policy found.\n";
  std::cout << "  objective           = " << std::fixed << std::setprecision(3)
            << policy.objective << "\n";
  std::cout << "  total_shrink        = " << policy.total_shrink << "\n";
  std::cout << "  total_local_cost    = " << policy.total_local_cost << "\n";
  std::cout << "  exact_messages      = " << policy.exact_messages << " / " << edges.size()
            << " edges\n";

  std::cout << "\nAssignments:\n";
  for (const auto & assignment : policy.assignments) {
    std::cout << "  edge " << assignment.edge_id << " -> plan "
              << assignment.assigned_plan_id
              << " | shrink=" << assignment.boundary_shrink
              << " | " << assignment.explanation << "\n";
  }

  std::cout << "\n=== Why this protocol is different ===\n";
  std::cout << "1) Sketches are SOUND: cloud reasons over certified envelopes, not raw streams.\n";
  std::cout << "2) Exactification is conflict-triggered: only risky edges send fine-grained "
    "witnesses.\n";
  std::cout << "3) Cloud optimizes separator synthesis to minimize lost local freedom "
    "(boundary shrink).\n";

  std::cout << "\n=== Baseline comparison (communication only) ===\n";
  std::cout << "Always-exactify baseline exact messages = " << edges.size() << "\n";
  std::cout << "Protocol exact messages               = " << policy.exact_messages << "\n";
  std::cout << "Saved exact messages                  = "
            << static_cast<int>(edges.size()) - policy.exact_messages << "\n";

  return 0;
}
