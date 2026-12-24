import { computed, observable } from "mobx";

import { CheckedState, TreeModel, TreeNodeModel } from "../checkbox_tree/model";

import type { LocalisationModel } from "./model";

type VisibilityKey = Extract<keyof LocalisationModel, `${string}Visible`>;

class VisibilityGroup implements TreeNodeModel {
  readonly leaf = false;
  @observable expanded = false;

  constructor(
    readonly label: string,
    readonly children: TreeNodeModel[],
  ) {}

  @computed
  get checked(): CheckedState {
    if (this.children.every((child) => child.checked === CheckedState.Checked)) return CheckedState.Checked;
    if (this.children.every((child) => child.checked === CheckedState.Unchecked)) return CheckedState.Unchecked;
    return CheckedState.Indeterminate;
  }

  set checked(state: CheckedState) {
    for (const child of this.children) child.checked = state;
  }
}

/** Each leaf reads and writes the same observable used by the 3D scene. */
export function createVisibilityTree(model: LocalisationModel): TreeModel {
  function layer(label: string, key: VisibilityKey): TreeNodeModel {
    return {
      label,
      leaf: true,
      expanded: false,
      children: [],
      get checked() {
        return model[key] ? CheckedState.Checked : CheckedState.Unchecked;
      },
      set checked(state: CheckedState) {
        model[key] = state === CheckedState.Checked;
      },
    };
  }

  return {
    usePessimisticToggle: false,
    nodes: [
      new VisibilityGroup("Field", [
        layer("Playing surface", "fieldVisible"),
        layer("Grid", "gridVisible"),
        layer("Field line points", "fieldLinePointsVisible"),
        layer("Intersections", "fieldIntersectionsVisible"),
      ]),
      new VisibilityGroup("Objects", [
        layer("Robots", "robotVisible"),
        layer("Balls", "ballVisible"),
        layer("Goals", "goalsVisible"),
      ]),
      new VisibilityGroup("Team", [
        layer("Purpose", "purposeLabelVisible"),
        layer("Time to ball", "timeToBallVisible"),
        layer("Support position", "supportPositionVisible"),
        layer("Teammates", "teammatesVisible"),
        layer("Teammate ball", "teammateBallVisible"),
      ]),
      new VisibilityGroup("Debug", [
        layer("Hypotheses", "hypothesesVisible"),
        layer("Uncertainty", "uncertaintyVisible"),
        layer("Camera projection", "cameraProjectionVisible"),
        layer("Camera lines", "cameraLinesVisible"),
        layer("Walk path", "walkToDebugVisible"),
      ]),
    ],
  };
}
