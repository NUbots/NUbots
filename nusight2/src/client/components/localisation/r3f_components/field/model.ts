import { observable } from "mobx";

import { FIELD_PRESETS, FieldDimensions } from "../../../../../shared/field/dimensions";

export class FieldModel {
  @observable dimensions: FieldDimensions;
  @observable fieldColor: string;
  @observable lineColor: string;
  /** "auto" to draw the field the robots describe, otherwise the name of one of the controller's presets. */
  @observable fieldType: string;
  /** The field from the last FieldDescription a robot sent, drawn while `fieldType` is "auto". */
  @observable.ref robotDimensions?: FieldDimensions;
  @observable blueGoalColor: string;
  @observable yellowGoalColor: string;

  constructor({ dimensions, fieldColor, lineColor, fieldType, blueGoalColor, yellowGoalColor }: FieldModelOpts) {
    this.dimensions = dimensions;
    this.fieldColor = fieldColor;
    this.lineColor = lineColor;
    this.fieldType = fieldType;
    this.blueGoalColor = blueGoalColor;
    this.yellowGoalColor = yellowGoalColor;
  }

  static of() {
    return new FieldModel({
      dimensions: new FieldDimensions(FIELD_PRESETS.lab),
      fieldColor: "#00cc00",
      lineColor: "#ffffff",
      fieldType: "auto",
      blueGoalColor: "#0000ff",
      yellowGoalColor: "#ffff00",
    });
  }
}

interface FieldModelOpts {
  dimensions: FieldDimensions;
  fieldColor: string;
  lineColor: string;
  fieldType: string;
  blueGoalColor: string;
  yellowGoalColor: string;
}
