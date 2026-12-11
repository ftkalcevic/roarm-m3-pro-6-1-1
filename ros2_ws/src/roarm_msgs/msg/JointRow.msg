# One joint's state, for display (e.g. a Lichtblick/Foxglove Table panel).
string name
float64 rad        # URDF convention
float64 deg        # same angle in degrees
float64 load       # raw servo load from the firmware (no unit)
float64 firmware   # raw firmware angle, radians, before sign/offset
