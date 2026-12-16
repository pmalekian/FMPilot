#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_1193032129493573386);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_9047063765651434677);
void pose_H_mod_fun(double *state, double *out_5869386955511768033);
void pose_f_fun(double *state, double dt, double *out_3944452115530839219);
void pose_F_fun(double *state, double dt, double *out_5657271950209135898);
void pose_h_4(double *state, double *unused, double *out_4679802583423284982);
void pose_H_4(double *state, double *unused, double *out_765361930844405887);
void pose_h_10(double *state, double *unused, double *out_1382662632166600931);
void pose_H_10(double *state, double *unused, double *out_7163330446243745996);
void pose_h_13(double *state, double *unused, double *out_2541361592117549432);
void pose_H_13(double *state, double *unused, double *out_6845269277472295042);
void pose_h_14(double *state, double *unused, double *out_7831448483779933881);
void pose_H_14(double *state, double *unused, double *out_3197878925495078642);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}