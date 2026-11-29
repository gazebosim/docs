# Filter collisions with bitmasks

Use collision bitmasks to let some objects pass through each other while
keeping other contacts active. This example drops three boxes in the same
column so you can see the effect of each mask.

## Run the example

Download [the example world](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10/examples/worlds/shapes_bitmask.sdf)
as `shapes_bitmask.sdf`. From the directory where you saved it, run

```bash
gz sim -r shapes_bitmask.sdf
```

The green box falls through the red box. The two boxes finish at the same
height on the ground, so one may hide the other in the scene. The yellow box
comes to rest above them.

For a numerical check, leave the simulation running and open another terminal.
Inspect the green box's pose after the boxes settle.

```bash
gz model --model greenBox --pose
```

The last number in the XYZ row is the height of the box's center. It should be
about `0.5` m. To run the same check without the GUI, start the simulator with
`gz sim -s -r shapes_bitmask.sdf`.

## Filter contacts in SDFormat

The example sets a mask inside each `<collision>` element. For the red box,
the contact settings are

```xml
<surface>
  <contact>
    <collide_bitmask>0x01</collide_bitmask>
  </contact>
</surface>
```

The three boxes use the following masks.

| Model | Mask | Low two bits |
| --- | --- | --- |
| `redBox` | `0x01` | `01` |
| `greenBox` | `0x02` | `10` |
| `yellowBox` | `0x03` | `11` |

With these settings, a bitwise AND compares the masks of two shapes. Red and
green share no set bits, so the simulator filters out their contact. Yellow
shares one bit with each of the other boxes, so it can collide with both.

To see the difference, change the green box's mask from `0x02` to `0x01` in
your copy of the world. Restart the simulation. Red and green now share a bit,
so the three boxes stack. The green box's center should now be about `1.5` m
above the ground.
