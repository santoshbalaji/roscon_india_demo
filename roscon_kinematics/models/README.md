# Demo MDN checkpoints

`seed_mdn.json` is a trained `roscon_mdn_v1` model for the default
`roscon_description` base_link → flange chain with a 0.01 rad joint margin.
It was trained from generated FK pairs, not hand-authored or random weights.
The JSON includes architecture, normalization, chain compatibility metadata,
training seed/history, and a held-out numerical inference fixture.

Training and measured limitations are documented in
[the learned IK guide](../docs/learned_ik.md). The model is distributed under the
package's [Apache 2.0 license](../LICENSE).

`track_mdn.json` is the separately trained seven-joint model for
`track_base → flange`, including the prismatic track. Both checkpoints use the
same architecture, data count, and training recipe. The joint margin is 0.01 in
each joint's native units (metres for the track, radians for the arm).
RViz training writes new checkpoints to the user's ROS directory, leaving these
bundled reference models unchanged.
