# Runtime detection envelope. Empty results retain the same stream identity.
# producer_id is a UUID created for each detector process, generation starts at 1
# and increments on model/class configuration changes. model_identity is the
# comma-separated model registry keys (or single-model stem), as in
# VisionInfo.database_location, used for this captured frame.
std_msgs/Header header
string producer_id
uint64 generation
string model_identity
# False is a configuration reset, never a completed empty inference.
bool observed
vision_msgs/Detection2D[] detections
