#ifndef TEENSY_PDR_PHYSICS_ENGINE_H
#define TEENSY_PDR_PHYSICS_ENGINE_H

extern const double GRAVITY;
extern const double VEHICLE_MASS;
extern const double PREDICTION_FREQUENCY;
extern const double PDR_MAX_EXPOSED_AREA_M2;
extern const double PDR_FLAT_PLATE_CD;

double clamp_deployment_percent(double deployment_percent);

double exposed_area_from_percent(double deployment_percent);

double calculate_drag_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
);

double predict_apogee_from_deployment(
    double deployment_percent,
    double altitude,
    double velocity
);

#endif
