import { WalkState } from "@proto/message/behaviour/state/WalkState";
import { GameState_TeamColourEnum } from "@proto/message/input/GameState";
import { RoboCup } from "@proto/message/input/RoboCup";
import { Sensors } from "@proto/message/input/Sensors";
import { Ball as LocalisationBall } from "@proto/message/localisation/Ball";
import { Field } from "@proto/message/localisation/Field";
import { Robots as LocalisationRobots } from "@proto/message/localisation/Robot";
import { CompressedImage } from "@proto/message/output/CompressedImage";
import { WalkToDebug } from "@proto/message/planning/WalkPath";
import { Purpose, SoccerPositionFromEnum } from "@proto/message/purpose/Purpose";
import { SupportPosition } from "@proto/message/purpose/SupportPosition";
import { TimeToBall } from "@proto/message/strategy/TimeToBall";
import { WalkInsideBoundedBox } from "@proto/message/strategy/WalkInsideBoundedBox";
import { FieldDescription, IFieldDescription } from "@proto/message/support/FieldDescription";
import { Overview } from "@proto/message/support/nusight/Overview";
import { FieldIntersections } from "@proto/message/vision/FieldIntersections";
import { FieldLines } from "@proto/message/vision/FieldLines";
import { Goals } from "@proto/message/vision/Goal";
import { Iiso3 } from "@proto/Transform";
import { action, runInAction } from "mobx";
import * as THREE from "three";

import { FieldDimensions } from "../../../shared/field/dimensions";
import { Matrix2 } from "../../../shared/math/matrix2";
import { Matrix3 } from "../../../shared/math/matrix3";
import { Matrix4 } from "../../../shared/math/matrix4";
import { Quaternion } from "../../../shared/math/quaternion";
import { Vector2 } from "../../../shared/math/vector2";
import { Vector3 } from "../../../shared/math/vector3";
import { Vector4 } from "../../../shared/math/vector4";
import { Timestamp } from "../../../shared/time/timestamp";
import { Network } from "../../network/network";
import { NUsightNetwork } from "../../network/nusight_network";
import { Lens } from "../camera/lens";
import { RobotModel } from "../robot/model";

import { DashboardRobotModel } from "./dashboard_components/dashboard_robot/model";
import { LocalisationModel } from "./model";
import { LocalisationRobotModel } from "./robot_model";
import { FieldIntersection } from "./robot_model";

export class LocalisationNetwork {
  constructor(
    private network: Network,
    private model: LocalisationModel,
  ) {
    this.network.on(Sensors, this.onSensors);
    this.network.on(Field, this.onField);
    this.network.on(LocalisationBall, this.onBall);
    this.network.on(LocalisationRobots, this.onRobots);
    this.network.on(FieldLines, this.onFieldLines);
    this.network.on(FieldIntersections, this.onFieldIntersections);
    this.network.on(Goals, this.onGoals);
    this.network.on(WalkToDebug, this.onWalkToDebug);
    this.network.on(FieldIntersections, this.onFieldIntersections);
    this.network.on(WalkInsideBoundedBox, this.WalkInsideBoundedBox);
    this.network.on(Purpose, this.onPurpose);
    this.network.on(SupportPosition, this.onSupportPosition);
    this.network.on(TimeToBall, this.onTimeToBall);
    this.network.on(RoboCup, this.onTeamCommunication);
    this.network.on(WalkState, this.onWalkState);
    this.network.on(Overview, this.onOverview);
    this.network.on(CompressedImage, this.onCompressedImage);
    this.network.on(FieldDescription, this.onFieldDescription);
  }

  static of(nusightNetwork: NUsightNetwork, model: LocalisationModel): LocalisationNetwork {
    const network = Network.of(nusightNetwork);
    return new LocalisationNetwork(network, model);
  }

  destroy() {
    this.network.off();
  }

  // Reverse lookup for protobuf enums
  getKey(enumType: any, enumValue: number) {
    return Object.keys(enumType).find((key) => enumType[key] === enumValue);
  }

  private onCompressedImage = async (robotModel: RobotModel, image: CompressedImage) => {
    const robot = LocalisationRobotModel.of(robotModel);

    // Decoding images is expensive, so only do it while a projection of the image is being shown
    if (!this.model.cameraProjectionVisible && !this.model.cameraLinesVisible) {
      if (robot.cameraImage) {
        runInAction(() => (robot.cameraImage = undefined));
      }
      return;
    }

    // Image data or lens will be missing for empty NBS packets (emitted by the nbs scrubber when there's no image
    // packet at a requested timestamp)
    if (!image.data || !image.lens || !image.Hcw || !image.dimensions) {
      return;
    }

    const { dimensions, data, Hcw, lens } = image;
    const timestamp = Timestamp.toSeconds(image.timestamp);

    const bitmap = await createImageBitmap(new Blob([data], { type: "image/jpeg" }), {
      colorSpaceConversion: "none",
      premultiplyAlpha: "none",
    });

    runInAction(() => {
      robot.cameraImage = {
        bitmap,
        width: dimensions.x!,
        height: dimensions.y!,
        timestamp,
        Hcw: Matrix4.from(Hcw),
        lens: new Lens({
          // The protobuf and NUsight projection enums share the same values
          projection: lens.projection as number,
          focalLength: lens.focalLength!,
          centre: Vector2.from(lens.centre),
          distortionCoefficients: Vector2.from(lens.k),
        }),
      };
    });
  };

  @action
  private onFieldDescription = (_robotModel: RobotModel, description: IFieldDescription) => {
    const d = description.dimensions;
    if (!d) {
      return;
    }

    const dimensions = new FieldDimensions({
      lineWidth: d.lineWidth,
      // The robot's config has no mark width, so use the same one as the presets
      markWidth: 0.1,
      fieldLength: d.fieldLength,
      fieldWidth: d.fieldWidth,
      goalDepth: d.goalDepth,
      goalWidth: d.goalWidth,
      goalAreaLength: d.goalAreaLength,
      goalAreaWidth: d.goalAreaWidth,
      penaltyAreaLength: d.penaltyAreaLength,
      penaltyAreaWidth: d.penaltyAreaWidth,
      goalCrossbarHeight: d.goalCrossbarHeight,
      goalPostDiameter: d.goalpostWidth,
      goalNetHeight: d.goalNetHeight,
      penaltyMarkDistance: d.penaltyMarkDistance,
      centerCircleDiameter: d.centerCircleDiameter,
      borderStripMinWidth: d.borderStripMinWidth,
    });

    // Robots resend their description in every overview packet, so only swap it in when it changes, to avoid
    // rebuilding the field each time
    const field = this.model.field;
    if (field.robotDimensions && sameDimensions(field.robotDimensions, dimensions)) {
      return;
    }
    field.robotDimensions = dimensions;
    if (field.fieldType === "auto") {
      field.dimensions = dimensions;
    }
  };

  @action
  private onField = (robotModel: RobotModel, field: Field) => {
    const robot = LocalisationRobotModel.of(robotModel);

    // Keep field-frame orientation fixed across team colours.
    robot.Hfw = Matrix4.from(field.Hfw);

    robot.covariance = Matrix3.from(field.covariance);
    robot.hypotheses = field.hypotheses.map((hypothesis) => Vector3.from(hypothesis));
    robot.associationLines = field.associationLines.map((line) => ({
      start: Vector3.from(line.start),
      end: Vector3.from(line.end),
    }));
  };

  @action
  private onWalkToDebug = (robotModel: RobotModel, walkToDebug: WalkToDebug) => {
    const robot = LocalisationRobotModel.of(robotModel);
    robot.Hrd = Matrix4.from(walkToDebug.Hrd);
    robot.maxAlignRadius = walkToDebug.maxAlignRadius;
    robot.minAlignRadius = walkToDebug.minAlignRadius;
    robot.angleToFinalHeading = walkToDebug.angleToFinalHeading;
    robot.angleToTarget = walkToDebug.angleToTarget;
    robot.translationalError = walkToDebug.translationalError;
    robot.minAngleError = walkToDebug.minAngleError;
    robot.maxAngleError = walkToDebug.maxAngleError;
    robot.velocityTarget = Vector3.from(walkToDebug.velocityTarget);
  };

  @action.bound
  private WalkInsideBoundedBox(robotModel: RobotModel, boundedBox: WalkInsideBoundedBox) {
    const robot = LocalisationRobotModel.of(robotModel);
    robot.boundingBox = {
      minX: boundedBox.xMin,
      maxX: boundedBox.xMax,
      minY: boundedBox.yMin,
      maxY: boundedBox.yMax,
    };
  }

  @action.bound
  private onPurpose(robotModel: RobotModel, purpose: Purpose) {
    const robot = LocalisationRobotModel.of(robotModel);
    const position = purpose.purpose;
    robot.purpose = SoccerPositionFromEnum[position!];

    robot.playerId = purpose.playerId!;

    // Update colour based on player id
    if (robot.playerId === 1) {
      robot.color = "blue";
    } else if (robot.playerId === 2) {
      robot.color = "purple";
    } else if (robot.playerId === 3) {
      robot.color = "red";
    } else if (robot.playerId === 4) {
      robot.color = "orange";
    } else if (robot.playerId === 5) {
      robot.color = "yellow";
    } else {
      robot.color = "black";
    }

    robot.teamColour = purpose.teamColour == GameState_TeamColourEnum.RED ? "red" : "blue";
  }

  @action.bound
  private onSupportPosition(robotModel: RobotModel, supportPosition: SupportPosition) {
    const robot = LocalisationRobotModel.of(robotModel);

    robot.desiredSupportPosition = Vector2.from(supportPosition.position);
  }

  @action.bound
  private onTimeToBall(robotModel: RobotModel, timeToBall: TimeToBall) {
    const robot = LocalisationRobotModel.of(robotModel);

    // This robot's own opinion of how long it - and each teammate it can see - would take to reach
    // the ball, keyed by player id (self included). Kept on the observing robot's own model rather
    // than the teammates' synthetic models since it's this robot's estimate, not the teammate's.
    robot.timeToBallEstimates = new Map(
      timeToBall.estimates.map((estimate) => [estimate.playerId!, estimate.timeToBall!]),
    );
  }

  @action.bound
  private onTeamCommunication(robotModel: RobotModel, message: RoboCup) {
    const robot = LocalisationRobotModel.of(robotModel);
    const pose = message.currentPose;
    if (!pose || pose.playerId === 0) {
      // player_id 0 means "unknown" - don't render it.
      return;
    }

    // Reuse a stable synthetic RobotModel per player id so LocalisationRobotModel.of(...) below
    // keeps returning the same instance (it's memoized by object identity), letting us render
    // teammates with the exact same <K1>/<PurposeLabel> components used for our own robot.
    let teammate = robot.teammates.get(pose.playerId);
    if (!teammate) {
      teammate = LocalisationRobotModel.of(
        RobotModel.of({
          id: `teammate-${pose.playerId}`,
          connected: true,
          type: robotModel.type,
          enabled: true,
          name: `Teammate ${pose.playerId}`,
          address: "",
          port: 0,
        }),
      );
      robot.teammates.set(pose.playerId, teammate);
    }

    const x = pose.position?.x ?? 0;
    const y = pose.position?.y ?? 0;
    const yaw = pose.position?.z ?? 0;
    // Undo RobotCommunication.cpp's mixed-team-protocol 180 degree rotation (negate x and y,
    // rotate yaw by pi) applied before broadcasting, so teammates render in their true on-field
    // position and orientation.
    const rotation = Matrix4.fromRotationZ(yaw + Math.PI);
    const Hft = new Matrix4(rotation.x, rotation.y, rotation.z, new Vector4(-x, -y, 0, 1));

    // This model's own Hfw defaults to identity, so setting Htw/Hcw to Hft's inverse makes its
    // computed Hft/Hfc equal the broadcast pose directly.
    teammate.Htw = Hft.invert();
    teammate.Hcw = Hft.invert();
    teammate.playerId = pose.playerId;
    teammate.purpose = message.goingForBall ? "GOING FOR BALL" : "";

    // The ball position this teammate is reporting, if it has actually seen one (age is -1 when
    // the ball hasn't been seen). Reuses the same rBFf computed getter and <Ball> component as our
    // own ball by storing the already field-space (and x/y-unflipped) position as "world space" on
    // this synthetic model, whose Hfw is identity - same trick used for Htw/Hcw above.
    const ball = message.ball;
    if (ball?.position && ball.age >= 0) {
      teammate.ball = { rBWw: new Vector3(-ball.position.x, -ball.position.y, ball.position.z) };
    } else {
      teammate.ball = undefined;
    }
  }

  @action.bound
  private onFieldLines(robotModel: RobotModel, fieldLines: FieldLines) {
    const robot = LocalisationRobotModel.of(robotModel);
    robot.fieldLinePoints.rPWw = fieldLines.rPWw.map((rPWw) => Vector3.from(rPWw));
  }

  @action.bound
  private onBall(robotModel: RobotModel, ball: LocalisationBall) {
    const robot = LocalisationRobotModel.of(robotModel);
    robot.ball = { rBWw: Vector3.from(ball.rBWw) };
  }

  @action.bound
  private onRobots(robotModel: RobotModel, localisation_robots: LocalisationRobots) {
    const robot = LocalisationRobotModel.of(robotModel);
    robot.robots = localisation_robots.robots.map((localisation_robot) => {
      return {
        id: localisation_robot.id!,
        rRWw: Vector3.from(localisation_robot.rRWw),
        color: localisation_robot.teammate ? robot.teamColour : robot.teamColour === "red" ? "blue" : "red",
      };
    });
  }

  @action.bound
  private onFieldIntersections(robotModel: RobotModel, fieldIntersections: FieldIntersections) {
    const robot = LocalisationRobotModel.of(robotModel);

    robot.rIWw = fieldIntersections.intersections.map((intersection) => {
      let intersection_type = "";
      if (intersection.type === 0) {
        intersection_type = "UNKNOWN";
      } else if (intersection.type === 1) {
        intersection_type = "L_INTERSECTION";
      } else if (intersection.type === 2) {
        intersection_type = "T_INTERSECTION";
      } else if (intersection.type === 3) {
        intersection_type = "X_INTERSECTION";
      }

      return new FieldIntersection({ type: intersection_type, position: Vector3.from(intersection.rIWw) });
    });
  }

  @action.bound
  private onGoals(robotModel: RobotModel, goalsMessage: Goals) {
    const { Hcw, goals } = goalsMessage;
    const Hwc = Matrix4.from(Hcw).invert();
    const robot = LocalisationRobotModel.of(robotModel);
    robot.goals.points = goals.map((goal) => ({
      bottom: Vector3.from(goal.post?.bottom).multiplyScalar(goal.post!.distance!).applyMatrix4(Hwc),
      top: Vector3.from(goal.post?.top).multiplyScalar(goal.post!.distance!).applyMatrix4(Hwc),
    }));
  }

  @action
  private onSensors = (robotModel: RobotModel, sensors: Sensors) => {
    // Ignore empty Sensors packets which may be emitted by the nbs scrubber
    // when there's no Sensors data at a requested timestamp).
    if (!sensors.Htw) {
      return;
    }

    const robot = LocalisationRobotModel.of(robotModel);

    const { rotation: Rwt } = decompose(new THREE.Matrix4().copy(fromProtoMat44(sensors.Htw!)).invert());
    robot.Htw = Matrix4.from(sensors.Htw);
    robot.Hrw = Matrix4.from(sensors.Hrw);
    if (sensors.Hcw) {
      robot.Hcw = Matrix4.from(sensors.Hcw);
    }
    robot.Rwt = new Quaternion(Rwt.x, Rwt.y, Rwt.z, Rwt.w);

    robot.motors.rightShoulderPitch.angle = sensors.servo[0].presentPosition!;
    robot.motors.leftShoulderPitch.angle = sensors.servo[1].presentPosition!;
    robot.motors.rightShoulderRoll.angle = sensors.servo[2].presentPosition!;
    robot.motors.leftShoulderRoll.angle = sensors.servo[3].presentPosition!;
    robot.motors.rightElbow.angle = sensors.servo[4].presentPosition!;
    robot.motors.leftElbow.angle = sensors.servo[5].presentPosition!;
    robot.motors.rightHipYaw.angle = sensors.servo[6].presentPosition!;
    robot.motors.leftHipYaw.angle = sensors.servo[7].presentPosition!;
    robot.motors.rightHipRoll.angle = sensors.servo[8].presentPosition!;
    robot.motors.leftHipRoll.angle = sensors.servo[9].presentPosition!;
    robot.motors.rightHipPitch.angle = sensors.servo[10].presentPosition!;
    robot.motors.leftHipPitch.angle = sensors.servo[11].presentPosition!;
    robot.motors.rightKnee.angle = sensors.servo[12].presentPosition!;
    robot.motors.leftKnee.angle = sensors.servo[13].presentPosition!;
    robot.motors.rightAnklePitch.angle = sensors.servo[14].presentPosition!;
    robot.motors.leftAnklePitch.angle = sensors.servo[15].presentPosition!;
    robot.motors.rightAnkleRoll.angle = sensors.servo[16].presentPosition!;
    robot.motors.leftAnkleRoll.angle = sensors.servo[17].presentPosition!;
    robot.motors.headPan.angle = sensors.servo[18].presentPosition!;
    robot.motors.headTilt.angle = sensors.servo[19].presentPosition!;
    robot.motors.rightElbowYaw.angle = sensors.servo[20].presentPosition!;
    robot.motors.leftElbowYaw.angle = sensors.servo[21].presentPosition!;
  };

  @action.bound
  private onWalkState(robotModel: RobotModel, walk_state: WalkState) {
    const robot = LocalisationRobotModel.of(robotModel);

    // If phase changed, add current trajectories to history before updating
    if (robot.walkPhase !== walk_state.phase && robot.torsoTrajectory.length > 0) {
      robot.addToTrajectoryHistory(robot.torsoTrajectoryF, robot.swingFootTrajectoryF);
    }

    // Update current state
    robot.torsoTrajectory = walk_state.torsoTrajectory.map((pose) => Matrix4.from(pose));
    robot.swingFootTrajectory = walk_state.swingFootTrajectory.map((pose) => Matrix4.from(pose));
    robot.Hwp = Matrix4.from(walk_state.Hwp);
    robot.walkPhase = walk_state.phase;
  }

  @action
  private onOverview = (robotModel: RobotModel, overview: Overview) => {
    // The overview carries the field the robot is playing on, which the "Auto (from robot)" field type draws
    if (overview.fieldDescription) {
      this.onFieldDescription(robotModel, overview.fieldDescription);
    }

    const robot = DashboardRobotModel.of(robotModel);

    // Timestamp this message was sent (for comparison with last seen)
    robot.time = Timestamp.toSeconds(overview.timestamp);

    // The id number of the robot
    robot.playerId = overview.robotId;

    // Name of the executing binary
    robot.roleName = overview.roleName;

    // Battery as a value between 0 and 1 (percentage)
    robot.battery = overview.battery;

    // Voltage (in volts!)
    robot.voltage = overview.voltage;

    // The position of the robot on the field in field coordinates
    // overview.robotPosition is a 3 sized vector (x,y,heading)
    robot.robotPosition = Vector3.from(overview.robotPosition);
    robot.robotPositionCovariance = Matrix3.from(overview.robotPositionCovariance);

    // The position of the ball in field coordinates
    robot.ballPosition = Vector2.from(overview.ballPosition);
    robot.ballCovariance = Matrix2.from(overview.ballPositionCovariance);

    // The location on the field the robot wants to kick in field coordinates
    robot.kickTarget = Vector2.from(overview.kickTarget);

    // The game mode the robot thinks it is
    robot.gameMode = overview.gameMode;
    robot.gamePhase = overview.gamePhase;
    robot.penaltyReason = overview.penaltyReason;

    // The last time we had a camera image, saw a ball/goal
    robot.lastCameraImage = Timestamp.toSeconds(overview.lastCameraImage);
    robot.lastSeenBall = Timestamp.toSeconds(overview.lastSeenBall);
    robot.lastSeenGoal = Timestamp.toSeconds(overview.lastSeenGoal);

    // The walk command and
    robot.walkCommand = Vector3.from(overview.walkCommand);
  };
}

function decompose(m: THREE.Matrix4): {
  translation: THREE.Vector3;
  rotation: THREE.Quaternion;
  scale: THREE.Vector3;
} {
  const translation = new THREE.Vector3();
  const rotation = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  m.decompose(translation, rotation, scale);
  return { translation, rotation, scale };
}

function fromProtoMat44(m: Iiso3): THREE.Matrix4 {
  return new THREE.Matrix4().set(
    m!.x!.x!,
    m!.y!.x!,
    m!.z!.x!,
    m!.t!.x!,
    m!.x!.y!,
    m!.y!.y!,
    m!.z!.y!,
    m!.t!.y!,
    m!.x!.z!,
    m!.y!.z!,
    m!.z!.z!,
    m!.t!.z!,
    m!.x!.t!,
    m!.y!.t!,
    m!.z!.t!,
    m!.t!.t!,
  );
}

const FIELD_DIMENSION_KEYS = [
  "lineWidth",
  "markWidth",
  "fieldLength",
  "fieldWidth",
  "goalDepth",
  "goalWidth",
  "goalAreaLength",
  "goalAreaWidth",
  "penaltyAreaLength",
  "penaltyAreaWidth",
  "goalCrossbarHeight",
  "goalPostDiameter",
  "goalNetHeight",
  "penaltyMarkDistance",
  "centerCircleDiameter",
  "borderStripMinWidth",
] as const;

function sameDimensions(a: FieldDimensions, b: FieldDimensions): boolean {
  return FIELD_DIMENSION_KEYS.every((key) => a[key] === b[key]);
}
