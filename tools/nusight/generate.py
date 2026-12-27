#!/usr/bin/env python3
#
# MIT License
#
# Copyright (c) 2026 NUbots
#
# This file is part of the NUbots codebase.
# See https://github.com/NUbots/NUbots for further info.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#

"""
Generate a new NUsight component (page) and register it in main.tsx.

Usage:
    ./b nusight generate battery_status
    ./b nusight generate battery_status --no-robot-selector

The component is created in nusight2/src/client/components/<name>/ with install, create, model, controller,
network, view, icon and style files. By default the view shows a single robot chosen with a robot selector;
--no-robot-selector instead generates a view that shows every enabled robot at once.
"""

import os
import re
import sys
import textwrap

import b

# Paths are built from the repository root so the command works from any directory
COMPONENTS_DIR = os.path.join(b.project_dir, "nusight2", "src", "client", "components")
MAIN_TSX = os.path.join(b.project_dir, "nusight2", "src", "client", "main.tsx")

# snake_case: lowercase letters/digits separated by single underscores, starting with a letter, e.g. battery_status
NAME_PATTERN = re.compile(r"^[a-z][a-z0-9]*(_[a-z0-9]+)*$")


def register(command):
    command.description = "Generate a new NUsight component and register it in main.tsx"
    command.add_argument("name", help="the component name in snake_case, e.g. battery_status")
    command.add_argument(
        "--no-robot-selector",
        action="store_true",
        help="generate a component that shows all robots at once, without a robot selector",
    )


def run(name, no_robot_selector, **kwargs):
    """Validate the name, write the component files and register the component in main.tsx."""

    # Check the name format
    if not NAME_PATTERN.match(name):
        sys.stderr.write(f"Invalid name '{name}': use snake_case, e.g. battery_status\n")
        sys.exit(1)

    # Build the name variants
    words = name.split("_")  # ["battery", "status"]
    pascal = "".join(w.capitalize() for w in words)  # BatteryStatus
    label = " ".join(w.capitalize() for w in words)  # Battery Status

    # Refuse if the name is already in use
    path = os.path.join(COMPONENTS_DIR, name)
    if os.path.exists(path):
        sys.stderr.write(f"The component folder {path} already exists.\nComponent generation aborted.\n")
        sys.exit(1)
    with open(MAIN_TSX) as f:
        main_text = f.read()
    if f"install{pascal}(" in main_text:
        sys.stderr.write(f"main.tsx already contains install{pascal}.\nComponent generation aborted.\n")
        sys.exit(1)

    # Prepare the new main.tsx before creating anything, so a problem leaves no half-made component behind
    try:
        new_main_text = register_in_main(main_text, pascal, name)
    except ValueError as e:
        sys.stderr.write(f"{e}\nComponent generation aborted.\n")
        sys.exit(1)

    # Write every file of the component (only model, controller and view differ without the robot selector)
    os.makedirs(path)
    print("Created", path)
    contents = {
        "install.tsx": generate_install(pascal, name, label),
        "create.tsx": generate_create(pascal, name, label),
        "model.ts": generate_model(pascal, name, label, no_robot_selector),
        "controller.ts": generate_controller(pascal, name, label, no_robot_selector),
        "network.ts": generate_network(pascal, name, label),
        "view.tsx": generate_view(pascal, name, label, no_robot_selector),
        "icon.tsx": generate_icon(pascal, name, label),
        "style.module.css": generate_style(pascal, name, label),
    }
    for filename, content in contents.items():
        file_path = os.path.join(path, filename)
        with open(file_path, "w") as output:
            output.write(content)
        print("\t", file_path)

    # Register the component in main.tsx
    with open(MAIN_TSX, "w") as f:
        f.write(new_main_text)
    print(f"Registered install{pascal} in", MAIN_TSX)


def register_in_main(main_text, pascal, name):
    """
    Return main_text with the import and install lines of the new component added.

    The import is placed in alphabetical order among the component imports and the install call is placed after
    the last existing install call. Raises ValueError if main.tsx does not contain either of them.
    """
    lines = main_text.splitlines(keepends=True)

    # Lines like: import { installLogs } from "./components/logs/install";
    component_import = re.compile(r'^import .* from "\./components/([^"]+)";$')
    # Lines like: installLogs({ nav, appModel, nusightNetwork, Menu });
    install_call = re.compile(r"^install[A-Z]\w*\(\{ nav, appModel, nusightNetwork, Menu \}\);$")

    import_indices = [i for i, line in enumerate(lines) if component_import.match(line.rstrip("\n"))]
    install_indices = [i for i, line in enumerate(lines) if install_call.match(line.rstrip("\n"))]
    if not import_indices or not install_indices:
        raise ValueError("Could not find the component imports and install calls in main.tsx.")

    # Add the install call after the last one (do this first: it is below the imports, so the import index stays valid)
    lines.insert(install_indices[-1] + 1, f"install{pascal}({{ nav, appModel, nusightNetwork, Menu }});\n")

    # Add the import before the first component import whose path comes later alphabetically
    new_path = f"{name}/install"
    import_position = import_indices[-1] + 1
    for i in import_indices:
        if component_import.match(lines[i].rstrip("\n")).group(1) > new_path:
            import_position = i
            break
    lines.insert(import_position, f'import {{ install{pascal} }} from "./components/{new_path}";\n')

    return "".join(lines)


# Templates for the component files.
# {pascal}, {name} and {label} are filled in by str.format (e.g. BatteryStatus, battery_status, Battery Status);
# braces that belong to the generated TypeScript/CSS are written as {{ and }}.


def generate_install(pascal, name, label):
    template = textwrap.dedent(
        """\
        import React from "react";
        import {{ ComponentType }} from "react";

        import {{ NavigationConfiguration }} from "../../navigation";
        import {{ NUsightNetwork }} from "../../network/nusight_network";
        import {{ AppModel }} from "../app/model";

        import Icon from "./icon";

        export function install{pascal}({{
          nav,
          appModel,
          nusightNetwork,
          Menu,
        }}: {{
          nav: NavigationConfiguration;
          appModel: AppModel;
          nusightNetwork: NUsightNetwork;
          Menu: ComponentType;
        }}) {{
          nav.addRoute({{
            path: "/{name}",
            Icon,
            label: "{label}",
            Content: React.lazy(async () => {{
              const {{ create{pascal}View }} = await import("./create");
              return {{
                default: create{pascal}View({{ appModel, nusightNetwork, Menu }}),
              }};
            }}),
          }});
        }}
        """
    )
    return template.format(pascal=pascal, name=name, label=label)


def generate_create(pascal, name, label):
    template = textwrap.dedent(
        """\
        import React from "react";
        import {{ ComponentType }} from "react";

        import {{ NUsightNetwork }} from "../../network/nusight_network";
        import {{ AppModel }} from "../app/model";

        import {{ {pascal}Controller }} from "./controller";
        import {{ {pascal}Model }} from "./model";
        import {{ {pascal}Network }} from "./network";
        import {{ {pascal}View }} from "./view";

        export function create{pascal}View({{
          appModel,
          nusightNetwork,
          Menu,
        }}: {{
          appModel: AppModel;
          nusightNetwork: NUsightNetwork;
          Menu: ComponentType;
        }}) {{
          const model = {pascal}Model.of(appModel);
          return () => {{
            React.useEffect(() => {pascal}Network.of(nusightNetwork).destroy);
            const controller = {pascal}Controller.of();
            return <{pascal}View controller={{controller}} model={{model}} Menu={{Menu}} />;
          }};
        }}
        """
    )
    return template.format(pascal=pascal, name=name, label=label)


def generate_model(pascal, name, label, no_robot_selector):
    selector_template = textwrap.dedent(
        """\
        import {{ computed }} from "mobx";
        import {{ observable }} from "mobx";

        import {{ memoize }} from "../../base/memoize";
        import {{ AppModel }} from "../app/model";
        import {{ RobotModel }} from "../robot/model";

        export class {pascal}Model {{
          @observable.ref selectedRobot?: {pascal}RobotModel;

          constructor(private appModel: AppModel) {{}}

          static of = memoize((appModel: AppModel) => {{
            return new {pascal}Model(appModel);
          }});

          @computed
          get robots(): RobotModel[] {{
            return this.appModel.robots.filter((r) => r.enabled);
          }}
        }}

        export class {pascal}RobotModel {{
          @observable lastUpdate?: Date;

          constructor(readonly robotModel: RobotModel) {{}}

          static of = memoize((robotModel: RobotModel) => {{
            return new {pascal}RobotModel(robotModel);
          }});
        }}
        """
    )

    no_selector_template = textwrap.dedent(
        """\
        import {{ computed }} from "mobx";
        import {{ observable }} from "mobx";

        import {{ memoize }} from "../../base/memoize";
        import {{ AppModel }} from "../app/model";
        import {{ RobotModel }} from "../robot/model";

        export class {pascal}Model {{
          constructor(private appModel: AppModel) {{}}

          static of = memoize((appModel: AppModel) => {{
            return new {pascal}Model(appModel);
          }});

          @computed
          get robots(): {pascal}RobotModel[] {{
            return this.appModel.robots.filter((r) => r.enabled).map((r) => {pascal}RobotModel.of(r));
          }}
        }}

        export class {pascal}RobotModel {{
          @observable lastUpdate?: Date;

          constructor(readonly robotModel: RobotModel) {{}}

          static of = memoize((robotModel: RobotModel) => {{
            return new {pascal}RobotModel(robotModel);
          }});
        }}
        """
    )

    if no_robot_selector:
        template = no_selector_template
    else:
        template = selector_template

    return template.format(pascal=pascal, name=name, label=label)


def generate_controller(pascal, name, label, no_robot_selector):
    selector_template = textwrap.dedent(
        """\
        import {{ RobotModel }} from "../robot/model";

        import {{ {pascal}RobotModel }} from "./model";
        import {{ {pascal}Model }} from "./model";

        export class {pascal}Controller {{
          static of() {{
            return new {pascal}Controller();
          }}

          onSelectRobot(model: {pascal}Model, robot?: RobotModel) {{
            model.selectedRobot = robot && {pascal}RobotModel.of(robot);
          }}
        }}
        """
    )

    no_selector_template = textwrap.dedent(
        """\
        export class {pascal}Controller {{
          static of() {{
            return new {pascal}Controller();
          }}
        }}
        """
    )

    if no_robot_selector:
        template = no_selector_template
    else:
        template = selector_template

    return template.format(pascal=pascal, name=name, label=label)


def generate_network(pascal, name, label):
    template = textwrap.dedent(
        """\
        import {{ Sensors }} from "@proto/message/input/Sensors";
        import {{ action }} from "mobx";

        import {{ Network }} from "../../network/network";
        import {{ NUsightNetwork }} from "../../network/nusight_network";
        import {{ RobotModel }} from "../robot/model";

        import {{ {pascal}RobotModel }} from "./model";

        export class {pascal}Network {{
          constructor(private network: Network) {{
            this.network.on(Sensors, this.onSensors);
          }}

          static of(nusightNetwork: NUsightNetwork): {pascal}Network {{
            const network = Network.of(nusightNetwork);
            return new {pascal}Network(network);
          }}

          destroy = () => {{
            this.network.off();
          }};

          @action.bound
          private onSensors(robotModel: RobotModel, _packet: Sensors) {{
            const robot = {pascal}RobotModel.of(robotModel);
            robot.lastUpdate = new Date();
          }}
        }}
        """
    )
    return template.format(pascal=pascal, name=name, label=label)


def generate_view(pascal, name, label, no_robot_selector):
    selector_template = textwrap.dedent(
        """\
        import {{ PropsWithChildren }} from "react";
        import React from "react";
        import {{ action }} from "mobx";
        import {{ observer }} from "mobx-react";

        import {{ RobotModel }} from "../robot/model";
        import {{ RobotSelectorSingle }} from "../robot_selector_single/view";

        import {{ {pascal}Controller }} from "./controller";
        import {{ {pascal}Model }} from "./model";
        import styles from "./style.module.css";

        @observer
        export class {pascal}View extends React.Component<{{
          controller: {pascal}Controller;
          model: {pascal}Model;
          Menu: React.ComponentType<PropsWithChildren>;
        }}> {{
          render() {{
            const {{
              model: {{ selectedRobot, robots }},
              Menu,
            }} = this.props;
            return (
              <div className={{styles.{pascal}}}>
                <Menu>
                  <div className={{styles.selector}}>
                    <RobotSelectorSingle
                      autoSelect={{true}}
                      robots={{robots}}
                      selected={{selectedRobot?.robotModel}}
                      onSelect={{this.onSelectRobot}}
                    />
                  </div>
                </Menu>
                {{selectedRobot && (
                  <div className={{styles.content}}>
                    <div>{{selectedRobot.robotModel.name}}</div>
                    <div>Last Sensors message: {{selectedRobot.lastUpdate?.toLocaleTimeString() ?? "none yet"}}</div>
                  </div>
                )}}
              </div>
            );
          }}

          @action.bound
          private onSelectRobot(robot?: RobotModel) {{
            this.props.controller.onSelectRobot(this.props.model, robot);
          }}
        }}
        """
    )

    no_selector_template = textwrap.dedent(
        """\
        import {{ PropsWithChildren }} from "react";
        import React from "react";
        import {{ observer }} from "mobx-react";

        import {{ {pascal}Controller }} from "./controller";
        import {{ {pascal}Model }} from "./model";
        import styles from "./style.module.css";

        @observer
        export class {pascal}View extends React.Component<{{
          controller: {pascal}Controller;
          model: {pascal}Model;
          Menu: React.ComponentType<PropsWithChildren>;
        }}> {{
          render() {{
            const {{
              model: {{ robots }},
              Menu,
            }} = this.props;
            return (
              <div className={{styles.{pascal}}}>
                <Menu />
                <div className={{styles.content}}>
                  <ul>
                    {{robots.map((robot) => (
                      <li key={{robot.robotModel.id}}>
                        {{robot.robotModel.name}} — Last Sensors message: {{robot.lastUpdate?.toLocaleTimeString() ?? "none yet"}}
                      </li>
                    ))}}
                  </ul>
                </div>
              </div>
            );
          }}
        }}
        """
    )

    if no_robot_selector:
        template = no_selector_template
    else:
        template = selector_template

    return template.format(pascal=pascal, name=name, label=label)


def generate_icon(pascal, name, label):
    template = textwrap.dedent(
        """\
        import React from "react";

        import {{ Icon }} from "../icon/view";

        export default function Icon{pascal}() {{
          return <Icon>widgets</Icon>;
        }}
        """
    )
    return template.format(pascal=pascal, name=name, label=label)


def generate_style(pascal, name, label):
    template = textwrap.dedent(
        """\
        .{pascal} {{
          flex-grow: 1;
          flex-shrink: 1;

          display: flex;
          flex-direction: column;
          text-align: center;
          position: relative;
          width: 100%;
          height: 100%;
        }}

        .selector {{
          height: 100%;
          display: flex;
          align-items: center;
          justify-content: flex-end;
        }}

        .content {{
          flex-grow: 1;
          position: relative;
        }}
        """
    )
    return template.format(pascal=pascal, name=name, label=label)
