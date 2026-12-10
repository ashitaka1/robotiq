# [`robotiq` module](https://github.com/viam-modules/robotiq)

This branch, `viamdemo-registry` of the fork `ashitaka1/robotiq`, is the source of the private registry module `viamdemo:robotiq` in the viamdemo organization. It is the fork's `main` with this module ID, and Viam's cloud build compiles it for linux/amd64 and linux/arm64. The module's model is `viamdemo:robotiq:2f-grippers`, because the registry lists a module's models only when they are in the module's namespace. The module also registers upstream's model name, `viam:robotiq:2f-grippers`, so that a config written for `viam:robotiq` works after its module entry names `viamdemo:robotiq`. The rest of this README describes the model under upstream's name.

To publish a new version, merge the fork's `main` into this branch, push it, and start the cloud build with a `viam login` to the organization:

```sh
viam module build start --version <version> --ref viamdemo-registry --platforms linux/amd64,linux/arm64
viam module build list   # Done when the version is in the registry
```

This [robotiq module](https://app.viam.com/module/viam/robotiq) implements a robotiq [2f-grippers gripper](https://robotiq.com/products/adaptive-grippers#Two-Finger-Gripper), using the [`rdk:component:gripper` API](https://docs.viam.com/appendix/apis/components/gripper/).

> [!NOTE]
> Before configuring your gripper, you must [create a machine](https://docs.viam.com/cloud/machines/#add-a-new-machine).

Navigate to the [**CONFIGURE** tab](https://docs.viam.com/configure/) of your [machine](https://docs.viam.com/fleet/machines/) in the [Viam app](https://app.viam.com/).
[Add gripper / robotiq:2f-grippers to your machine](https://docs.viam.com/configure/#components).

## Configure your 2f-grippers gripper

Copy and paste the following attributes into your JSON configuration:
```json
{
  "host": "<your-gripper-ip-address>"
}
```

### Attributes

The following attributes are available for `viam:robotiq:2f-grippers` grippers:

| Attribute | Type | Required? | Description |
| --------- | ---- | --------- | ----------  |
| `host` | string | **Required** | The host address of your gripper machine. |
| `force` | int | Optional | The grip force, from `0` to `255`, which the gripper's `FOR` register takes. Default: `200`. |
| `speed` | int | Optional | The jaw speed, from `0` to `255`, which the gripper's `SPE` register takes. Default: `255`. |

Every move, including `set`, sets the gripper's go-to bit (`GTO 1`). `Stop` clears it, and the gripper ignores position requests while it is clear, so the next move after a `Stop` moves the jaws again.

When the module starts, it reads the gripper's status registers. If the gripper is activated (`ACT 1`, `STA 3`) and has no fault (`FLT 0`), the module leaves the jaws where they are, so a part that they hold stays held, and it doesn't measure the open and close limits, which stay at `0` and `255`. Otherwise it resets and activates the gripper, which closes and opens the jaws, and then measures the limits by opening and closing the jaws. The module's log says which of the two it did.

## Example configuration

```json
  {
      "name": "<your-robotiq-2f-grippers-name>",
      "model": "viam:robotiq:2f-grippers",
      "type": "gripper",
      "namespace": "rdk",
      "attributes": {
        "host": "0.0.0.0"
      },
      "depends_on": []
  }
```

### DoCommand

Raw position control. Robotiq units: `0` = fully open, `255` = fully closed (bounded by the open and close limits, which the module measures when it activates the gripper). Any other command returns an error.

**`get`** — Read the current jaw position.
```json
{ "get": true }
```
Returns:
```json
{ "pos": 230 }
```

**`set`** — Move the jaw to a raw position. Values are clamped to `0`–`255` and rounded. Blocks until the jaw stops (arrives or stalls on an object) unless `wait` is `false`.
```json
{ "set": 128 }
```
Returns:
```json
{ "position": 128 }
```

With `"wait": false` the target is sent and the call returns immediately. The gripper retargets mid-motion, so a stream of these (e.g. from teleop at 60 Hz) tracks the latest value without waiting for the jaw to arrive.
```json
{ "set": 128, "wait": false }
```

### Collision geometry

The gripper reports a static (0-DoF) kinematic model, so it appears in the frame system, the 3D visualizer and motion planning. By default it carries four boxes approximating a 2F-85 in its fully open pose:

| Box | Size X × Y × Z (mm) | Notes |
| --- | ------------------- | ----- |
| `body` | 85 × 75 × 90 | Chassis, from the mounting face |
| `linkage` | 150 × 40 × 60 | Knuckles, full open width |
| `finger-left`, `finger-right` | 15 × 40 × 50 each | Fingertips at x = ±50 mm; the gap between the pads stays free for grasped objects |

X is the jaw travel axis and Z points out of the gripper. The frame origin is the closed fingertip: the mounting face sits 163 mm behind it, so set the component's frame `translation` to the TCP offset from the arm flange (coupling thickness + 163 mm, about `z: 174` on a UR coupling). The coupling is not modeled.

To use your own shape instead (for example on a 2F-140), set `frame.geometry` on the component; it replaces the default boxes.

### Next Steps
- To test your gripper, expand the **TEST** section of its configuration pane or go to the [**CONTROL** tab](https://docs.viam.com/fleet/control/).
- To write code against your gripper, use one of the [available SDKs](https://docs.viam.com/sdks/).
- To view examples using a gripper component, explore [these tutorials](https://docs.viam.com/tutorials/).
