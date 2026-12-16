#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_5409877552259846191);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_9096761246324099083);
void car_H_mod_fun(double *state, double *out_6179428371035919318);
void car_f_fun(double *state, double dt, double *out_5637971475505771172);
void car_F_fun(double *state, double dt, double *out_1280538116275080221);
void car_h_25(double *state, double *unused, double *out_1942803016931193081);
void car_H_25(double *state, double *unused, double *out_2656447721046427641);
void car_h_24(double *state, double *unused, double *out_1751511416088445718);
void car_H_24(double *state, double *unused, double *out_3919124085545090460);
void car_h_30(double *state, double *unused, double *out_4315280860297175889);
void car_H_30(double *state, double *unused, double *out_138114762539179014);
void car_h_26(double *state, double *unused, double *out_9129789945751530082);
void car_H_26(double *state, double *unused, double *out_6397951039920483865);
void car_h_27(double *state, double *unused, double *out_2886312869832855516);
void car_H_27(double *state, double *unused, double *out_2085479308644764203);
void car_h_29(double *state, double *unused, double *out_751136658421166834);
void car_H_29(double *state, double *unused, double *out_372116581775213170);
void car_h_28(double *state, double *unused, double *out_2115360397827990129);
void car_H_28(double *state, double *unused, double *out_4710282435294317404);
void car_h_31(double *state, double *unused, double *out_7351312230937834685);
void car_H_31(double *state, double *unused, double *out_2625801759169467213);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}