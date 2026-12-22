import { ExtensionContext } from "@foxglove/extension";

import { initBehaviorBoard } from "./BehaviorBoard";
import { initSpeedGauge, initSteeringWheel } from "./DriveGauges";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "Behavior board", initPanel: initBehaviorBoard });
  extensionContext.registerPanel({ name: "Speed gauge", initPanel: initSpeedGauge });
  extensionContext.registerPanel({ name: "Steering wheel", initPanel: initSteeringWheel });
}
