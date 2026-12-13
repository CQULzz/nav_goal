# Metres. Bit k marks a measured score for body heading k*pi/4 CCW.
# A measured zero is distinct from a missing channel. All values in [0,1].
float64 x_m
float64 y_m
float64[8] scores
uint8 known_mask
bool hard_obstacle
bool pivot_allowed
# Always relative to world east, independent of the two input axes.
bool forbid_westward
