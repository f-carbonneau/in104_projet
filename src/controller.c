#include "rocket_api.h"
#include <math.h>
#define M_PI 3.14159265358979323846

/* --- Paramètres PID --- */
#define KP_ANGLE     10    /* correction proportionnelle sur l'angle */
#define KD_ANGLE     1.8    /* amortissement sur la vitesse angulaire */
#define WAYPOINT_RADIUS 40.0  /* distance pour considérer un waypoint atteint */
#define MAX_THROTTLE  0.01  /* poussée max du moteur principal */
#define ALIGN_THRESHOLD 0.1 /* seuil d'alignement avant d'accélérer (radians) */

/* Normalise un angle dans [-pi, pi] */
static double wrap_angle(double a) {
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void controller_step(const ControlInput *input, ControlOutput *output)
{
    /* Waypoint cible */
    double tx = input->target_waypoint.x;
    double ty = input->target_waypoint.y;

    /* Direction vers le waypoint */
    double dx = tx - input->state.x;
    double dy = ty - input->state.y;
    double dist = sqrt(dx*dx + dy*dy);

    /* Angle désiré : atan2 adapté à la convention (theta=0 = vers le haut, y vers le bas) */
    double desired_theta = atan2(dx, -dy);

    /* Erreur angulaire */
    double angle_error = wrap_angle(desired_theta - input->state.theta);

    /* Correction PD sur l'angle */
    double correction = KP_ANGLE * angle_error - KD_ANGLE * input->state.omega;

    /* Clamp correction dans [-1, 1] */
    if (correction >  1.0) correction =  1.0;
    if (correction < -1.0) correction = -1.0;

    /* Boosters : correction positive = tourner à droite = booster gauche */
    double left_booster  = 0.0;
    double right_booster = 0.0;

    if (correction > 0.0)
        left_booster  = correction;
    else
        right_booster = -correction;

    /* Throttle principal : seulement si bien aligné */
    double abs_error = angle_error < 0 ? -angle_error : angle_error;
    double align_factor = 1.0 - (abs_error / M_PI);
    if (align_factor < 0.0) align_factor = 0.0;

    /* Réduire la poussée si on est proche du waypoint */
    double speed_factor = 1.0;
    if (dist < 80.0)
        speed_factor = dist / 80.0;

    double main_throttle = MAX_THROTTLE * align_factor * align_factor * speed_factor;
    
    /* Freinage progressif sur tous les waypoints */
    double vx = input->state.vx;
    double vy = input->state.vy;
    double speed = sqrt(vx*vx + vy*vy);

    if (speed > 80.0)
        main_throttle *= 0.3;
    else if (speed > 50.0)
        main_throttle *= 0.6;

    int is_last = (input->waypoint_index >= input->waypoint_count - 1);
    if (is_last && dist < 150.0)
        main_throttle *= (dist / 150.0);

    /* Sortie */
    output->main_throttle  = main_throttle;
    output->left_booster   = left_booster;
    output->right_booster  = right_booster;
}