# Validation and pool checklist

## Release checks

The reference environment used Python 3.12 on Linux, NumPy 1.26.4 and OpenCV 4.11.0.86 (headless). The algorithm file is the original version 3 implementation. This release adds the Python interface, command-line logging, tests and ROS 2 adapter.

| Check | Result |
| --- | --- |
| Automated tests | 15 passed, covering complete and partial grids, row positioning, shuffled targets, missing context, tracking, JSON, raw pixel formats and compressed data |
| Moving demo | 120 frames. All four expected type and cell pairs appeared. No unexpected pair appeared. |
| Simulated underwater replay | 375 frames. All four marker types appeared over time. No grid position was returned on the unlabelled background. |
| JSON contract | All 495 output records validated against the included schema. |
| ROS 2 packaging | The package built with colcon. ROS image conversion was tested using message-shaped fixtures. Live ROS discovery, topic transport and the actual camera still need the bench test. |

These checks use synthetic material and related templates. They measure software behaviour on those inputs. They do not predict pool accuracy. The installation steps assume a working host Python and camera driver. No hardware, Jetson, tether or Mac GUI was available for direct validation.

## What the detector does

1. Find candidate quadrilaterals and correct their perspective.
2. Compare each black symbol against embedded masks at several scales and rotations. Weak matches require supporting evidence from the coloured rim. The similarity score is not a probability.
3. Locate the wall using its outline and dividers or its end strips. Partial views use letter shapes, spacing and the wall divider. The frame midpoint has no role in row selection.
4. Confirm a label after at least five observations spanning 0.40 seconds. Confirm a grid location with at least three observations spanning 0.25 seconds. A direct track can retain a confirmed cell for up to 0.6 seconds after losing the letters. A visual patch match can bridge a missed contour for up to 0.23 seconds. Both mechanisms expire.

The map shows the current frame. For a historical mission log, record JSON Lines separately and keep the source video with the same timestamps.

## Bench and pool work

- [ ] Verify the camera is upright and unmirrored. Check the green end on the left, the red end on the right, letters A–F and rows 1 above 2.
- [ ] Print the four [practice plates](../assets/Subbots_Pier_Markers.pdf) on Letter at 100%. Verify the 100 mm line and the finished 150 mm plate sides. Seal the targets for pool use.
- [ ] Set up a nominal 3 m by 1 m practice wall with 0.5 m cells and readable column headers. Photograph the chosen ground truth before each run.
- [ ] Test the complete wall, only two or three columns, tilted approaches and transitions through glare. Move at least one marker between runs to expose hard-coded positions.
- [ ] Record the camera stream through the final housing at the intended tether bitrate. Keep the unannotated pilot feed available separately.
- [ ] Compare every first two-second label with ground truth. Record wrong names, wrong cells, unresolved cells, time to first stable label and time continuously visible. Aim to hold each marker in view for at least three seconds during practice.
- [ ] Test with no targets, only letters, the crack scale, loss of video and reconnection. Verify the consumer clears stale results.
- [ ] Recheck the current competition rules with the team before a scored run. The package contains no operator controls that choose a marker or its grid square.

If tuning is necessary, begin with focus, glare and camera exposure. Record difficult sequences before editing the match threshold, class margin or temporal gates in `subbots_pier/pier_grid_v3.py`. Keep other recordings separate for validation and run the regression tests after each change.
