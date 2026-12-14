# Metric 6-DoF pose from qualified, measured Euclidean target coordinates.
# Snapshot anchors provide tracking only; an arbitrary reference image does not
# establish metric object coordinates or an absolute plane normal.
#
# NOT geometry_msgs/PoseWithCovarianceStamped, and the reason is load-bearing:
# a covariance asserts a UNIMODAL distribution -- "probably near the mean".
# Planar pose carries a FLIP AMBIGUITY, which is bimodal -- "one of two
# places", mirrored about zero. Encoding that as a covariance would
# misrepresent the single property that makes this safe to act on, so the two
# branches' disagreement rides explicitly in *_spread_deg instead.
#
# A consumer deciding whether to FIRE must read the spreads, never the point
# estimate alone. `square_within(tol)` in mongla_vision/anchor/pose.py is the
# reference implementation of that test.

std_msgs/Header header      # stamp = the CAPTURE instant of the frame matched
string producer_id         # originating detector process UUID
uint64 generation          # originating model/class configuration generation
string model_identity      # model selection used for this observation
string target_label         # the class the pose was solved for, as OBSERVED by
                            # the producer; empty = unknown, which a firing gate
                            # refuses (#76)

bool ok                     # false => every field below is meaningless
string reason               # why not, when ok is false

float32 yaw_deg             # + = the board's face is turned to our LEFT (its outward normal points left)
float32 pitch_deg           # + = normal points DOWN
float32 roll_deg            # in-plane
float32 range_m             # camera-to-target slant distance: norm(tvec), metres
float64 optical_depth_m     # camera-frame tvec.z for projection; NaN if unavailable

float32 yaw_spread_deg      # how far apart the two flip branches are
float32 pitch_spread_deg    #   -- the WIDTH of the answer, not its error bar

float32 off_axis_deg        # total angle off the board's normal (point estimate)
float32 reproj_px           # how well the pose explains the pixels it was fit to
float32 ambiguity           # best/second reprojection error; ->1.0 = indistinguishable
uint16 n_points             # RANSAC inliers the pose was fitted from

# The OTHER planar-PnP branch and the bearing to the target (issue #55). The
# two branches are mirror images about the viewing ray; carrying both lets the
# fuser decide between them by a change of viewpoint, not by which one the
# solver happened to prefer.
# WARNING: `branches_valid` is the only thing that says these were filled. A float32
# defaults to 0.0, and a 0 deg mirror or a 0 deg bearing is a plausible lie.
bool branches_valid
float32 alt_yaw_deg         # the other branch's yaw, same convention as yaw_deg
float32 bearing_deg         # + = target centre RIGHT of the optical axis
