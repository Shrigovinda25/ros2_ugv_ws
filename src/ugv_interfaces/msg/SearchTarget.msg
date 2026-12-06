# WGS84 geodetic search target. Coordinates are not a TF frame or ENU pose.
string target_id
float64 latitude
float64 longitude
# Altitude is meaningful only when altitude_valid is true; datum is explicit.
float64 altitude
bool altitude_valid
string altitude_datum
# Priority is ordered so that a larger value is more urgent; confidence is [0, 1].
uint8 priority
float32 confidence
# Detection source time, not the time the target was received by the UGV.
builtin_interfaces/Time detected_at
string source_id
