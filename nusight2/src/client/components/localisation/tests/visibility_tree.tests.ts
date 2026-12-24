import { runInAction } from "mobx";
import { beforeEach, describe, expect, it } from "vitest";

import { createMockInstance } from "../../../../shared/base/testing/create_mock_instance";
import { AppModel } from "../../app/model";
import { CheckedState, TreeNodeModel } from "../../checkbox_tree/model";
import { LocalisationController } from "../controller";
import { LocalisationModel } from "../model";

describe("Localisation visibility tree", () => {
  const controller = LocalisationController.of();
  let model: LocalisationModel;
  let team: TreeNodeModel;

  beforeEach(() => {
    model = LocalisationModel.of(createMockInstance(AppModel));
    team = model.visibilityTree.nodes.find((node) => node.label === "Team")!;
  });

  it("keeps the initial layer settings and shows partially selected groups", () => {
    expect(team.checked).toBe(CheckedState.Indeterminate);
    expect(model.purposeLabelVisible).toBe(true);
    expect(model.teammatesVisible).toBe(false);
    expect(model.visibilityTree.nodes.flatMap((group) => group.children)).toHaveLength(17);
  });

  it("selects every layer in a mixed group, then clears the group without changing other layers", () => {
    controller.onVisibilityCheck(team);
    expect(team.checked).toBe(CheckedState.Checked);
    expect(model.teammatesVisible).toBe(true);
    expect(model.teammateBallVisible).toBe(true);
    expect(model.uncertaintyVisible).toBe(false);

    controller.onVisibilityCheck(team);
    expect(team.checked).toBe(CheckedState.Unchecked);
    expect(model.purposeLabelVisible).toBe(false);
    expect(model.teammatesVisible).toBe(false);
    expect(model.ballVisible).toBe(true);
  });

  it("expands a group independently of its selection and toggles a layer from its label", () => {
    controller.onVisibilityRowClick(team);
    expect(team.expanded).toBe(true);
    expect(team.checked).toBe(CheckedState.Indeterminate);

    controller.onVisibilityRowClick(team.children.find((node) => node.label === "Teammate ball")!);
    expect(model.teammateBallVisible).toBe(true);
    expect(model.teammatesVisible).toBe(false);
    expect(team.expanded).toBe(true);
  });

  it("reflects changes made directly to a layer without a second copy of visibility state", () => {
    const objects = model.visibilityTree.nodes.find((node) => node.label === "Objects")!;
    expect(objects.checked).toBe(CheckedState.Checked);
    runInAction(() => {
      model.robotVisible = false;
    });
    expect(objects.checked).toBe(CheckedState.Indeterminate);
    expect(objects.children.find((node) => node.label === "Robots")!.checked).toBe(CheckedState.Unchecked);
    expect(model.ballVisible).toBe(true);
  });
});
