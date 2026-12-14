# Stato della parete seguita, nel frame del robot.

std_msgs/Header header
bool wall_detected
float32 distance
float32 angle

uint8 SIDE_LEFT = 0
uint8 SIDE_RIGHT = 1
uint8 side

float32 segment_length
uint16 inlier_count
float32 fit_residual

float32 front_distance

bool    ref_valid      # true se c'è un riferimento da inseguire
float32 ref_distance   # [m] distanza dal punto di riferimento
float32 ref_angle      # [rad] orientamento della parete (o della tangente) nel frame base
bool    ref_corner     # true se il riferimento è uno spigolo (estremo del segmento o punto isolato)
# I campi ref_* sono riferiti al punto di controllo (control_point_x davanti a base_link).
float32 wall_end_ahead # [m] lungo la parete, dal piede del punto di controllo all'estremo
                       # anteriore del segmento seguito; inf se il piede e' fuori dal segmento