// @vitest-environment node
import { describe, expect, it } from "vitest";

import { buildPlanRequest } from "@/features/planner/api/buildPlanRequest";
import { defaultSurvey, planningSettings } from "@/features/planner/model/defaults";
import type { Objective } from "@/features/planner/model/types";
import { demoCases } from "./demoCases";
import { cloneFleet, cloneSites, scenarios } from "./scenarios";

describe("demoCases", () => {
  it("keeps every case connected to a real scenario and presentation evidence", () => {
    const scenarioIds = new Set(scenarios.map((scenario) => scenario.id));
    const caseIds = new Set(demoCases.map((demoCase) => demoCase.id));

    expect(caseIds.size).toBe(demoCases.length);
    expect(demoCases.length).toBeGreaterThanOrEqual(8);
    for (const demoCase of demoCases) {
      expect(scenarioIds.has(demoCase.scenarioId)).toBe(true);
      expect(demoCase.highlights.length).toBeGreaterThanOrEqual(3);
      expect(demoCase.expectedEvidence.length).toBeGreaterThanOrEqual(3);
    }
  });

  it("contains a deliberately infeasible diagnostic case", () => {
    const diagnostic = demoCases.find((demoCase) => demoCase.id === "infeasible-weather");

    expect(diagnostic?.settings?.windSpeed).toBeGreaterThan(20);
  });
});

function demoRequest(caseId: string, objective: Objective, fleetLimit?: string) {
  const demo = demoCases.find((item) => item.id === caseId)!;
  const scenario = scenarios.find((item) => item.id === demo.scenarioId)!;
  const settings = planningSettings(scenario.altitude, demo.settings);
  if (fleetLimit !== undefined) settings.maximumActiveDrones = fleetLimit;
  if (objective === "balanced") settings.deadline = "30";
  return buildPlanRequest(objective, scenario.task, scenario, cloneFleet(),
    cloneSites(scenario), [], defaultSurvey, settings);
}

describe.each(["freeform-coverage", "productive-sorties", "neighbor-fields-joint"])("%s demo planning", (caseId) => {
  it.each(["time", "flight", "balanced"] as const)(
    "makes the available fleet usable on the first %s request",
    (objective) => {
      const request = demoRequest(caseId, objective);
      expect(request.drones).toHaveLength(3);
      expect(request.maximum_active_drones).toBeNull();
    },
  );

  it("keeps an explicit operator fleet limit when selecting completion time", () => {
    const request = demoRequest(caseId, "time", "1");
    expect(request.criterion).toBe("completion_time");
    expect(request.maximum_active_drones).toBe(1);
  });
});
