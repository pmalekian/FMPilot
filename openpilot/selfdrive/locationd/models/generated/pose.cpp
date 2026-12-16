#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_1193032129493573386) {
   out_1193032129493573386[0] = delta_x[0] + nom_x[0];
   out_1193032129493573386[1] = delta_x[1] + nom_x[1];
   out_1193032129493573386[2] = delta_x[2] + nom_x[2];
   out_1193032129493573386[3] = delta_x[3] + nom_x[3];
   out_1193032129493573386[4] = delta_x[4] + nom_x[4];
   out_1193032129493573386[5] = delta_x[5] + nom_x[5];
   out_1193032129493573386[6] = delta_x[6] + nom_x[6];
   out_1193032129493573386[7] = delta_x[7] + nom_x[7];
   out_1193032129493573386[8] = delta_x[8] + nom_x[8];
   out_1193032129493573386[9] = delta_x[9] + nom_x[9];
   out_1193032129493573386[10] = delta_x[10] + nom_x[10];
   out_1193032129493573386[11] = delta_x[11] + nom_x[11];
   out_1193032129493573386[12] = delta_x[12] + nom_x[12];
   out_1193032129493573386[13] = delta_x[13] + nom_x[13];
   out_1193032129493573386[14] = delta_x[14] + nom_x[14];
   out_1193032129493573386[15] = delta_x[15] + nom_x[15];
   out_1193032129493573386[16] = delta_x[16] + nom_x[16];
   out_1193032129493573386[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_9047063765651434677) {
   out_9047063765651434677[0] = -nom_x[0] + true_x[0];
   out_9047063765651434677[1] = -nom_x[1] + true_x[1];
   out_9047063765651434677[2] = -nom_x[2] + true_x[2];
   out_9047063765651434677[3] = -nom_x[3] + true_x[3];
   out_9047063765651434677[4] = -nom_x[4] + true_x[4];
   out_9047063765651434677[5] = -nom_x[5] + true_x[5];
   out_9047063765651434677[6] = -nom_x[6] + true_x[6];
   out_9047063765651434677[7] = -nom_x[7] + true_x[7];
   out_9047063765651434677[8] = -nom_x[8] + true_x[8];
   out_9047063765651434677[9] = -nom_x[9] + true_x[9];
   out_9047063765651434677[10] = -nom_x[10] + true_x[10];
   out_9047063765651434677[11] = -nom_x[11] + true_x[11];
   out_9047063765651434677[12] = -nom_x[12] + true_x[12];
   out_9047063765651434677[13] = -nom_x[13] + true_x[13];
   out_9047063765651434677[14] = -nom_x[14] + true_x[14];
   out_9047063765651434677[15] = -nom_x[15] + true_x[15];
   out_9047063765651434677[16] = -nom_x[16] + true_x[16];
   out_9047063765651434677[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_5869386955511768033) {
   out_5869386955511768033[0] = 1.0;
   out_5869386955511768033[1] = 0.0;
   out_5869386955511768033[2] = 0.0;
   out_5869386955511768033[3] = 0.0;
   out_5869386955511768033[4] = 0.0;
   out_5869386955511768033[5] = 0.0;
   out_5869386955511768033[6] = 0.0;
   out_5869386955511768033[7] = 0.0;
   out_5869386955511768033[8] = 0.0;
   out_5869386955511768033[9] = 0.0;
   out_5869386955511768033[10] = 0.0;
   out_5869386955511768033[11] = 0.0;
   out_5869386955511768033[12] = 0.0;
   out_5869386955511768033[13] = 0.0;
   out_5869386955511768033[14] = 0.0;
   out_5869386955511768033[15] = 0.0;
   out_5869386955511768033[16] = 0.0;
   out_5869386955511768033[17] = 0.0;
   out_5869386955511768033[18] = 0.0;
   out_5869386955511768033[19] = 1.0;
   out_5869386955511768033[20] = 0.0;
   out_5869386955511768033[21] = 0.0;
   out_5869386955511768033[22] = 0.0;
   out_5869386955511768033[23] = 0.0;
   out_5869386955511768033[24] = 0.0;
   out_5869386955511768033[25] = 0.0;
   out_5869386955511768033[26] = 0.0;
   out_5869386955511768033[27] = 0.0;
   out_5869386955511768033[28] = 0.0;
   out_5869386955511768033[29] = 0.0;
   out_5869386955511768033[30] = 0.0;
   out_5869386955511768033[31] = 0.0;
   out_5869386955511768033[32] = 0.0;
   out_5869386955511768033[33] = 0.0;
   out_5869386955511768033[34] = 0.0;
   out_5869386955511768033[35] = 0.0;
   out_5869386955511768033[36] = 0.0;
   out_5869386955511768033[37] = 0.0;
   out_5869386955511768033[38] = 1.0;
   out_5869386955511768033[39] = 0.0;
   out_5869386955511768033[40] = 0.0;
   out_5869386955511768033[41] = 0.0;
   out_5869386955511768033[42] = 0.0;
   out_5869386955511768033[43] = 0.0;
   out_5869386955511768033[44] = 0.0;
   out_5869386955511768033[45] = 0.0;
   out_5869386955511768033[46] = 0.0;
   out_5869386955511768033[47] = 0.0;
   out_5869386955511768033[48] = 0.0;
   out_5869386955511768033[49] = 0.0;
   out_5869386955511768033[50] = 0.0;
   out_5869386955511768033[51] = 0.0;
   out_5869386955511768033[52] = 0.0;
   out_5869386955511768033[53] = 0.0;
   out_5869386955511768033[54] = 0.0;
   out_5869386955511768033[55] = 0.0;
   out_5869386955511768033[56] = 0.0;
   out_5869386955511768033[57] = 1.0;
   out_5869386955511768033[58] = 0.0;
   out_5869386955511768033[59] = 0.0;
   out_5869386955511768033[60] = 0.0;
   out_5869386955511768033[61] = 0.0;
   out_5869386955511768033[62] = 0.0;
   out_5869386955511768033[63] = 0.0;
   out_5869386955511768033[64] = 0.0;
   out_5869386955511768033[65] = 0.0;
   out_5869386955511768033[66] = 0.0;
   out_5869386955511768033[67] = 0.0;
   out_5869386955511768033[68] = 0.0;
   out_5869386955511768033[69] = 0.0;
   out_5869386955511768033[70] = 0.0;
   out_5869386955511768033[71] = 0.0;
   out_5869386955511768033[72] = 0.0;
   out_5869386955511768033[73] = 0.0;
   out_5869386955511768033[74] = 0.0;
   out_5869386955511768033[75] = 0.0;
   out_5869386955511768033[76] = 1.0;
   out_5869386955511768033[77] = 0.0;
   out_5869386955511768033[78] = 0.0;
   out_5869386955511768033[79] = 0.0;
   out_5869386955511768033[80] = 0.0;
   out_5869386955511768033[81] = 0.0;
   out_5869386955511768033[82] = 0.0;
   out_5869386955511768033[83] = 0.0;
   out_5869386955511768033[84] = 0.0;
   out_5869386955511768033[85] = 0.0;
   out_5869386955511768033[86] = 0.0;
   out_5869386955511768033[87] = 0.0;
   out_5869386955511768033[88] = 0.0;
   out_5869386955511768033[89] = 0.0;
   out_5869386955511768033[90] = 0.0;
   out_5869386955511768033[91] = 0.0;
   out_5869386955511768033[92] = 0.0;
   out_5869386955511768033[93] = 0.0;
   out_5869386955511768033[94] = 0.0;
   out_5869386955511768033[95] = 1.0;
   out_5869386955511768033[96] = 0.0;
   out_5869386955511768033[97] = 0.0;
   out_5869386955511768033[98] = 0.0;
   out_5869386955511768033[99] = 0.0;
   out_5869386955511768033[100] = 0.0;
   out_5869386955511768033[101] = 0.0;
   out_5869386955511768033[102] = 0.0;
   out_5869386955511768033[103] = 0.0;
   out_5869386955511768033[104] = 0.0;
   out_5869386955511768033[105] = 0.0;
   out_5869386955511768033[106] = 0.0;
   out_5869386955511768033[107] = 0.0;
   out_5869386955511768033[108] = 0.0;
   out_5869386955511768033[109] = 0.0;
   out_5869386955511768033[110] = 0.0;
   out_5869386955511768033[111] = 0.0;
   out_5869386955511768033[112] = 0.0;
   out_5869386955511768033[113] = 0.0;
   out_5869386955511768033[114] = 1.0;
   out_5869386955511768033[115] = 0.0;
   out_5869386955511768033[116] = 0.0;
   out_5869386955511768033[117] = 0.0;
   out_5869386955511768033[118] = 0.0;
   out_5869386955511768033[119] = 0.0;
   out_5869386955511768033[120] = 0.0;
   out_5869386955511768033[121] = 0.0;
   out_5869386955511768033[122] = 0.0;
   out_5869386955511768033[123] = 0.0;
   out_5869386955511768033[124] = 0.0;
   out_5869386955511768033[125] = 0.0;
   out_5869386955511768033[126] = 0.0;
   out_5869386955511768033[127] = 0.0;
   out_5869386955511768033[128] = 0.0;
   out_5869386955511768033[129] = 0.0;
   out_5869386955511768033[130] = 0.0;
   out_5869386955511768033[131] = 0.0;
   out_5869386955511768033[132] = 0.0;
   out_5869386955511768033[133] = 1.0;
   out_5869386955511768033[134] = 0.0;
   out_5869386955511768033[135] = 0.0;
   out_5869386955511768033[136] = 0.0;
   out_5869386955511768033[137] = 0.0;
   out_5869386955511768033[138] = 0.0;
   out_5869386955511768033[139] = 0.0;
   out_5869386955511768033[140] = 0.0;
   out_5869386955511768033[141] = 0.0;
   out_5869386955511768033[142] = 0.0;
   out_5869386955511768033[143] = 0.0;
   out_5869386955511768033[144] = 0.0;
   out_5869386955511768033[145] = 0.0;
   out_5869386955511768033[146] = 0.0;
   out_5869386955511768033[147] = 0.0;
   out_5869386955511768033[148] = 0.0;
   out_5869386955511768033[149] = 0.0;
   out_5869386955511768033[150] = 0.0;
   out_5869386955511768033[151] = 0.0;
   out_5869386955511768033[152] = 1.0;
   out_5869386955511768033[153] = 0.0;
   out_5869386955511768033[154] = 0.0;
   out_5869386955511768033[155] = 0.0;
   out_5869386955511768033[156] = 0.0;
   out_5869386955511768033[157] = 0.0;
   out_5869386955511768033[158] = 0.0;
   out_5869386955511768033[159] = 0.0;
   out_5869386955511768033[160] = 0.0;
   out_5869386955511768033[161] = 0.0;
   out_5869386955511768033[162] = 0.0;
   out_5869386955511768033[163] = 0.0;
   out_5869386955511768033[164] = 0.0;
   out_5869386955511768033[165] = 0.0;
   out_5869386955511768033[166] = 0.0;
   out_5869386955511768033[167] = 0.0;
   out_5869386955511768033[168] = 0.0;
   out_5869386955511768033[169] = 0.0;
   out_5869386955511768033[170] = 0.0;
   out_5869386955511768033[171] = 1.0;
   out_5869386955511768033[172] = 0.0;
   out_5869386955511768033[173] = 0.0;
   out_5869386955511768033[174] = 0.0;
   out_5869386955511768033[175] = 0.0;
   out_5869386955511768033[176] = 0.0;
   out_5869386955511768033[177] = 0.0;
   out_5869386955511768033[178] = 0.0;
   out_5869386955511768033[179] = 0.0;
   out_5869386955511768033[180] = 0.0;
   out_5869386955511768033[181] = 0.0;
   out_5869386955511768033[182] = 0.0;
   out_5869386955511768033[183] = 0.0;
   out_5869386955511768033[184] = 0.0;
   out_5869386955511768033[185] = 0.0;
   out_5869386955511768033[186] = 0.0;
   out_5869386955511768033[187] = 0.0;
   out_5869386955511768033[188] = 0.0;
   out_5869386955511768033[189] = 0.0;
   out_5869386955511768033[190] = 1.0;
   out_5869386955511768033[191] = 0.0;
   out_5869386955511768033[192] = 0.0;
   out_5869386955511768033[193] = 0.0;
   out_5869386955511768033[194] = 0.0;
   out_5869386955511768033[195] = 0.0;
   out_5869386955511768033[196] = 0.0;
   out_5869386955511768033[197] = 0.0;
   out_5869386955511768033[198] = 0.0;
   out_5869386955511768033[199] = 0.0;
   out_5869386955511768033[200] = 0.0;
   out_5869386955511768033[201] = 0.0;
   out_5869386955511768033[202] = 0.0;
   out_5869386955511768033[203] = 0.0;
   out_5869386955511768033[204] = 0.0;
   out_5869386955511768033[205] = 0.0;
   out_5869386955511768033[206] = 0.0;
   out_5869386955511768033[207] = 0.0;
   out_5869386955511768033[208] = 0.0;
   out_5869386955511768033[209] = 1.0;
   out_5869386955511768033[210] = 0.0;
   out_5869386955511768033[211] = 0.0;
   out_5869386955511768033[212] = 0.0;
   out_5869386955511768033[213] = 0.0;
   out_5869386955511768033[214] = 0.0;
   out_5869386955511768033[215] = 0.0;
   out_5869386955511768033[216] = 0.0;
   out_5869386955511768033[217] = 0.0;
   out_5869386955511768033[218] = 0.0;
   out_5869386955511768033[219] = 0.0;
   out_5869386955511768033[220] = 0.0;
   out_5869386955511768033[221] = 0.0;
   out_5869386955511768033[222] = 0.0;
   out_5869386955511768033[223] = 0.0;
   out_5869386955511768033[224] = 0.0;
   out_5869386955511768033[225] = 0.0;
   out_5869386955511768033[226] = 0.0;
   out_5869386955511768033[227] = 0.0;
   out_5869386955511768033[228] = 1.0;
   out_5869386955511768033[229] = 0.0;
   out_5869386955511768033[230] = 0.0;
   out_5869386955511768033[231] = 0.0;
   out_5869386955511768033[232] = 0.0;
   out_5869386955511768033[233] = 0.0;
   out_5869386955511768033[234] = 0.0;
   out_5869386955511768033[235] = 0.0;
   out_5869386955511768033[236] = 0.0;
   out_5869386955511768033[237] = 0.0;
   out_5869386955511768033[238] = 0.0;
   out_5869386955511768033[239] = 0.0;
   out_5869386955511768033[240] = 0.0;
   out_5869386955511768033[241] = 0.0;
   out_5869386955511768033[242] = 0.0;
   out_5869386955511768033[243] = 0.0;
   out_5869386955511768033[244] = 0.0;
   out_5869386955511768033[245] = 0.0;
   out_5869386955511768033[246] = 0.0;
   out_5869386955511768033[247] = 1.0;
   out_5869386955511768033[248] = 0.0;
   out_5869386955511768033[249] = 0.0;
   out_5869386955511768033[250] = 0.0;
   out_5869386955511768033[251] = 0.0;
   out_5869386955511768033[252] = 0.0;
   out_5869386955511768033[253] = 0.0;
   out_5869386955511768033[254] = 0.0;
   out_5869386955511768033[255] = 0.0;
   out_5869386955511768033[256] = 0.0;
   out_5869386955511768033[257] = 0.0;
   out_5869386955511768033[258] = 0.0;
   out_5869386955511768033[259] = 0.0;
   out_5869386955511768033[260] = 0.0;
   out_5869386955511768033[261] = 0.0;
   out_5869386955511768033[262] = 0.0;
   out_5869386955511768033[263] = 0.0;
   out_5869386955511768033[264] = 0.0;
   out_5869386955511768033[265] = 0.0;
   out_5869386955511768033[266] = 1.0;
   out_5869386955511768033[267] = 0.0;
   out_5869386955511768033[268] = 0.0;
   out_5869386955511768033[269] = 0.0;
   out_5869386955511768033[270] = 0.0;
   out_5869386955511768033[271] = 0.0;
   out_5869386955511768033[272] = 0.0;
   out_5869386955511768033[273] = 0.0;
   out_5869386955511768033[274] = 0.0;
   out_5869386955511768033[275] = 0.0;
   out_5869386955511768033[276] = 0.0;
   out_5869386955511768033[277] = 0.0;
   out_5869386955511768033[278] = 0.0;
   out_5869386955511768033[279] = 0.0;
   out_5869386955511768033[280] = 0.0;
   out_5869386955511768033[281] = 0.0;
   out_5869386955511768033[282] = 0.0;
   out_5869386955511768033[283] = 0.0;
   out_5869386955511768033[284] = 0.0;
   out_5869386955511768033[285] = 1.0;
   out_5869386955511768033[286] = 0.0;
   out_5869386955511768033[287] = 0.0;
   out_5869386955511768033[288] = 0.0;
   out_5869386955511768033[289] = 0.0;
   out_5869386955511768033[290] = 0.0;
   out_5869386955511768033[291] = 0.0;
   out_5869386955511768033[292] = 0.0;
   out_5869386955511768033[293] = 0.0;
   out_5869386955511768033[294] = 0.0;
   out_5869386955511768033[295] = 0.0;
   out_5869386955511768033[296] = 0.0;
   out_5869386955511768033[297] = 0.0;
   out_5869386955511768033[298] = 0.0;
   out_5869386955511768033[299] = 0.0;
   out_5869386955511768033[300] = 0.0;
   out_5869386955511768033[301] = 0.0;
   out_5869386955511768033[302] = 0.0;
   out_5869386955511768033[303] = 0.0;
   out_5869386955511768033[304] = 1.0;
   out_5869386955511768033[305] = 0.0;
   out_5869386955511768033[306] = 0.0;
   out_5869386955511768033[307] = 0.0;
   out_5869386955511768033[308] = 0.0;
   out_5869386955511768033[309] = 0.0;
   out_5869386955511768033[310] = 0.0;
   out_5869386955511768033[311] = 0.0;
   out_5869386955511768033[312] = 0.0;
   out_5869386955511768033[313] = 0.0;
   out_5869386955511768033[314] = 0.0;
   out_5869386955511768033[315] = 0.0;
   out_5869386955511768033[316] = 0.0;
   out_5869386955511768033[317] = 0.0;
   out_5869386955511768033[318] = 0.0;
   out_5869386955511768033[319] = 0.0;
   out_5869386955511768033[320] = 0.0;
   out_5869386955511768033[321] = 0.0;
   out_5869386955511768033[322] = 0.0;
   out_5869386955511768033[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_3944452115530839219) {
   out_3944452115530839219[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_3944452115530839219[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_3944452115530839219[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_3944452115530839219[3] = dt*state[12] + state[3];
   out_3944452115530839219[4] = dt*state[13] + state[4];
   out_3944452115530839219[5] = dt*state[14] + state[5];
   out_3944452115530839219[6] = state[6];
   out_3944452115530839219[7] = state[7];
   out_3944452115530839219[8] = state[8];
   out_3944452115530839219[9] = state[9];
   out_3944452115530839219[10] = state[10];
   out_3944452115530839219[11] = state[11];
   out_3944452115530839219[12] = state[12];
   out_3944452115530839219[13] = state[13];
   out_3944452115530839219[14] = state[14];
   out_3944452115530839219[15] = state[15];
   out_3944452115530839219[16] = state[16];
   out_3944452115530839219[17] = state[17];
}
void F_fun(double *state, double dt, double *out_5657271950209135898) {
   out_5657271950209135898[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_5657271950209135898[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_5657271950209135898[2] = 0;
   out_5657271950209135898[3] = 0;
   out_5657271950209135898[4] = 0;
   out_5657271950209135898[5] = 0;
   out_5657271950209135898[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_5657271950209135898[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_5657271950209135898[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_5657271950209135898[9] = 0;
   out_5657271950209135898[10] = 0;
   out_5657271950209135898[11] = 0;
   out_5657271950209135898[12] = 0;
   out_5657271950209135898[13] = 0;
   out_5657271950209135898[14] = 0;
   out_5657271950209135898[15] = 0;
   out_5657271950209135898[16] = 0;
   out_5657271950209135898[17] = 0;
   out_5657271950209135898[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_5657271950209135898[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_5657271950209135898[20] = 0;
   out_5657271950209135898[21] = 0;
   out_5657271950209135898[22] = 0;
   out_5657271950209135898[23] = 0;
   out_5657271950209135898[24] = 0;
   out_5657271950209135898[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_5657271950209135898[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_5657271950209135898[27] = 0;
   out_5657271950209135898[28] = 0;
   out_5657271950209135898[29] = 0;
   out_5657271950209135898[30] = 0;
   out_5657271950209135898[31] = 0;
   out_5657271950209135898[32] = 0;
   out_5657271950209135898[33] = 0;
   out_5657271950209135898[34] = 0;
   out_5657271950209135898[35] = 0;
   out_5657271950209135898[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_5657271950209135898[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_5657271950209135898[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_5657271950209135898[39] = 0;
   out_5657271950209135898[40] = 0;
   out_5657271950209135898[41] = 0;
   out_5657271950209135898[42] = 0;
   out_5657271950209135898[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_5657271950209135898[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_5657271950209135898[45] = 0;
   out_5657271950209135898[46] = 0;
   out_5657271950209135898[47] = 0;
   out_5657271950209135898[48] = 0;
   out_5657271950209135898[49] = 0;
   out_5657271950209135898[50] = 0;
   out_5657271950209135898[51] = 0;
   out_5657271950209135898[52] = 0;
   out_5657271950209135898[53] = 0;
   out_5657271950209135898[54] = 0;
   out_5657271950209135898[55] = 0;
   out_5657271950209135898[56] = 0;
   out_5657271950209135898[57] = 1;
   out_5657271950209135898[58] = 0;
   out_5657271950209135898[59] = 0;
   out_5657271950209135898[60] = 0;
   out_5657271950209135898[61] = 0;
   out_5657271950209135898[62] = 0;
   out_5657271950209135898[63] = 0;
   out_5657271950209135898[64] = 0;
   out_5657271950209135898[65] = 0;
   out_5657271950209135898[66] = dt;
   out_5657271950209135898[67] = 0;
   out_5657271950209135898[68] = 0;
   out_5657271950209135898[69] = 0;
   out_5657271950209135898[70] = 0;
   out_5657271950209135898[71] = 0;
   out_5657271950209135898[72] = 0;
   out_5657271950209135898[73] = 0;
   out_5657271950209135898[74] = 0;
   out_5657271950209135898[75] = 0;
   out_5657271950209135898[76] = 1;
   out_5657271950209135898[77] = 0;
   out_5657271950209135898[78] = 0;
   out_5657271950209135898[79] = 0;
   out_5657271950209135898[80] = 0;
   out_5657271950209135898[81] = 0;
   out_5657271950209135898[82] = 0;
   out_5657271950209135898[83] = 0;
   out_5657271950209135898[84] = 0;
   out_5657271950209135898[85] = dt;
   out_5657271950209135898[86] = 0;
   out_5657271950209135898[87] = 0;
   out_5657271950209135898[88] = 0;
   out_5657271950209135898[89] = 0;
   out_5657271950209135898[90] = 0;
   out_5657271950209135898[91] = 0;
   out_5657271950209135898[92] = 0;
   out_5657271950209135898[93] = 0;
   out_5657271950209135898[94] = 0;
   out_5657271950209135898[95] = 1;
   out_5657271950209135898[96] = 0;
   out_5657271950209135898[97] = 0;
   out_5657271950209135898[98] = 0;
   out_5657271950209135898[99] = 0;
   out_5657271950209135898[100] = 0;
   out_5657271950209135898[101] = 0;
   out_5657271950209135898[102] = 0;
   out_5657271950209135898[103] = 0;
   out_5657271950209135898[104] = dt;
   out_5657271950209135898[105] = 0;
   out_5657271950209135898[106] = 0;
   out_5657271950209135898[107] = 0;
   out_5657271950209135898[108] = 0;
   out_5657271950209135898[109] = 0;
   out_5657271950209135898[110] = 0;
   out_5657271950209135898[111] = 0;
   out_5657271950209135898[112] = 0;
   out_5657271950209135898[113] = 0;
   out_5657271950209135898[114] = 1;
   out_5657271950209135898[115] = 0;
   out_5657271950209135898[116] = 0;
   out_5657271950209135898[117] = 0;
   out_5657271950209135898[118] = 0;
   out_5657271950209135898[119] = 0;
   out_5657271950209135898[120] = 0;
   out_5657271950209135898[121] = 0;
   out_5657271950209135898[122] = 0;
   out_5657271950209135898[123] = 0;
   out_5657271950209135898[124] = 0;
   out_5657271950209135898[125] = 0;
   out_5657271950209135898[126] = 0;
   out_5657271950209135898[127] = 0;
   out_5657271950209135898[128] = 0;
   out_5657271950209135898[129] = 0;
   out_5657271950209135898[130] = 0;
   out_5657271950209135898[131] = 0;
   out_5657271950209135898[132] = 0;
   out_5657271950209135898[133] = 1;
   out_5657271950209135898[134] = 0;
   out_5657271950209135898[135] = 0;
   out_5657271950209135898[136] = 0;
   out_5657271950209135898[137] = 0;
   out_5657271950209135898[138] = 0;
   out_5657271950209135898[139] = 0;
   out_5657271950209135898[140] = 0;
   out_5657271950209135898[141] = 0;
   out_5657271950209135898[142] = 0;
   out_5657271950209135898[143] = 0;
   out_5657271950209135898[144] = 0;
   out_5657271950209135898[145] = 0;
   out_5657271950209135898[146] = 0;
   out_5657271950209135898[147] = 0;
   out_5657271950209135898[148] = 0;
   out_5657271950209135898[149] = 0;
   out_5657271950209135898[150] = 0;
   out_5657271950209135898[151] = 0;
   out_5657271950209135898[152] = 1;
   out_5657271950209135898[153] = 0;
   out_5657271950209135898[154] = 0;
   out_5657271950209135898[155] = 0;
   out_5657271950209135898[156] = 0;
   out_5657271950209135898[157] = 0;
   out_5657271950209135898[158] = 0;
   out_5657271950209135898[159] = 0;
   out_5657271950209135898[160] = 0;
   out_5657271950209135898[161] = 0;
   out_5657271950209135898[162] = 0;
   out_5657271950209135898[163] = 0;
   out_5657271950209135898[164] = 0;
   out_5657271950209135898[165] = 0;
   out_5657271950209135898[166] = 0;
   out_5657271950209135898[167] = 0;
   out_5657271950209135898[168] = 0;
   out_5657271950209135898[169] = 0;
   out_5657271950209135898[170] = 0;
   out_5657271950209135898[171] = 1;
   out_5657271950209135898[172] = 0;
   out_5657271950209135898[173] = 0;
   out_5657271950209135898[174] = 0;
   out_5657271950209135898[175] = 0;
   out_5657271950209135898[176] = 0;
   out_5657271950209135898[177] = 0;
   out_5657271950209135898[178] = 0;
   out_5657271950209135898[179] = 0;
   out_5657271950209135898[180] = 0;
   out_5657271950209135898[181] = 0;
   out_5657271950209135898[182] = 0;
   out_5657271950209135898[183] = 0;
   out_5657271950209135898[184] = 0;
   out_5657271950209135898[185] = 0;
   out_5657271950209135898[186] = 0;
   out_5657271950209135898[187] = 0;
   out_5657271950209135898[188] = 0;
   out_5657271950209135898[189] = 0;
   out_5657271950209135898[190] = 1;
   out_5657271950209135898[191] = 0;
   out_5657271950209135898[192] = 0;
   out_5657271950209135898[193] = 0;
   out_5657271950209135898[194] = 0;
   out_5657271950209135898[195] = 0;
   out_5657271950209135898[196] = 0;
   out_5657271950209135898[197] = 0;
   out_5657271950209135898[198] = 0;
   out_5657271950209135898[199] = 0;
   out_5657271950209135898[200] = 0;
   out_5657271950209135898[201] = 0;
   out_5657271950209135898[202] = 0;
   out_5657271950209135898[203] = 0;
   out_5657271950209135898[204] = 0;
   out_5657271950209135898[205] = 0;
   out_5657271950209135898[206] = 0;
   out_5657271950209135898[207] = 0;
   out_5657271950209135898[208] = 0;
   out_5657271950209135898[209] = 1;
   out_5657271950209135898[210] = 0;
   out_5657271950209135898[211] = 0;
   out_5657271950209135898[212] = 0;
   out_5657271950209135898[213] = 0;
   out_5657271950209135898[214] = 0;
   out_5657271950209135898[215] = 0;
   out_5657271950209135898[216] = 0;
   out_5657271950209135898[217] = 0;
   out_5657271950209135898[218] = 0;
   out_5657271950209135898[219] = 0;
   out_5657271950209135898[220] = 0;
   out_5657271950209135898[221] = 0;
   out_5657271950209135898[222] = 0;
   out_5657271950209135898[223] = 0;
   out_5657271950209135898[224] = 0;
   out_5657271950209135898[225] = 0;
   out_5657271950209135898[226] = 0;
   out_5657271950209135898[227] = 0;
   out_5657271950209135898[228] = 1;
   out_5657271950209135898[229] = 0;
   out_5657271950209135898[230] = 0;
   out_5657271950209135898[231] = 0;
   out_5657271950209135898[232] = 0;
   out_5657271950209135898[233] = 0;
   out_5657271950209135898[234] = 0;
   out_5657271950209135898[235] = 0;
   out_5657271950209135898[236] = 0;
   out_5657271950209135898[237] = 0;
   out_5657271950209135898[238] = 0;
   out_5657271950209135898[239] = 0;
   out_5657271950209135898[240] = 0;
   out_5657271950209135898[241] = 0;
   out_5657271950209135898[242] = 0;
   out_5657271950209135898[243] = 0;
   out_5657271950209135898[244] = 0;
   out_5657271950209135898[245] = 0;
   out_5657271950209135898[246] = 0;
   out_5657271950209135898[247] = 1;
   out_5657271950209135898[248] = 0;
   out_5657271950209135898[249] = 0;
   out_5657271950209135898[250] = 0;
   out_5657271950209135898[251] = 0;
   out_5657271950209135898[252] = 0;
   out_5657271950209135898[253] = 0;
   out_5657271950209135898[254] = 0;
   out_5657271950209135898[255] = 0;
   out_5657271950209135898[256] = 0;
   out_5657271950209135898[257] = 0;
   out_5657271950209135898[258] = 0;
   out_5657271950209135898[259] = 0;
   out_5657271950209135898[260] = 0;
   out_5657271950209135898[261] = 0;
   out_5657271950209135898[262] = 0;
   out_5657271950209135898[263] = 0;
   out_5657271950209135898[264] = 0;
   out_5657271950209135898[265] = 0;
   out_5657271950209135898[266] = 1;
   out_5657271950209135898[267] = 0;
   out_5657271950209135898[268] = 0;
   out_5657271950209135898[269] = 0;
   out_5657271950209135898[270] = 0;
   out_5657271950209135898[271] = 0;
   out_5657271950209135898[272] = 0;
   out_5657271950209135898[273] = 0;
   out_5657271950209135898[274] = 0;
   out_5657271950209135898[275] = 0;
   out_5657271950209135898[276] = 0;
   out_5657271950209135898[277] = 0;
   out_5657271950209135898[278] = 0;
   out_5657271950209135898[279] = 0;
   out_5657271950209135898[280] = 0;
   out_5657271950209135898[281] = 0;
   out_5657271950209135898[282] = 0;
   out_5657271950209135898[283] = 0;
   out_5657271950209135898[284] = 0;
   out_5657271950209135898[285] = 1;
   out_5657271950209135898[286] = 0;
   out_5657271950209135898[287] = 0;
   out_5657271950209135898[288] = 0;
   out_5657271950209135898[289] = 0;
   out_5657271950209135898[290] = 0;
   out_5657271950209135898[291] = 0;
   out_5657271950209135898[292] = 0;
   out_5657271950209135898[293] = 0;
   out_5657271950209135898[294] = 0;
   out_5657271950209135898[295] = 0;
   out_5657271950209135898[296] = 0;
   out_5657271950209135898[297] = 0;
   out_5657271950209135898[298] = 0;
   out_5657271950209135898[299] = 0;
   out_5657271950209135898[300] = 0;
   out_5657271950209135898[301] = 0;
   out_5657271950209135898[302] = 0;
   out_5657271950209135898[303] = 0;
   out_5657271950209135898[304] = 1;
   out_5657271950209135898[305] = 0;
   out_5657271950209135898[306] = 0;
   out_5657271950209135898[307] = 0;
   out_5657271950209135898[308] = 0;
   out_5657271950209135898[309] = 0;
   out_5657271950209135898[310] = 0;
   out_5657271950209135898[311] = 0;
   out_5657271950209135898[312] = 0;
   out_5657271950209135898[313] = 0;
   out_5657271950209135898[314] = 0;
   out_5657271950209135898[315] = 0;
   out_5657271950209135898[316] = 0;
   out_5657271950209135898[317] = 0;
   out_5657271950209135898[318] = 0;
   out_5657271950209135898[319] = 0;
   out_5657271950209135898[320] = 0;
   out_5657271950209135898[321] = 0;
   out_5657271950209135898[322] = 0;
   out_5657271950209135898[323] = 1;
}
void h_4(double *state, double *unused, double *out_4679802583423284982) {
   out_4679802583423284982[0] = state[6] + state[9];
   out_4679802583423284982[1] = state[7] + state[10];
   out_4679802583423284982[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_765361930844405887) {
   out_765361930844405887[0] = 0;
   out_765361930844405887[1] = 0;
   out_765361930844405887[2] = 0;
   out_765361930844405887[3] = 0;
   out_765361930844405887[4] = 0;
   out_765361930844405887[5] = 0;
   out_765361930844405887[6] = 1;
   out_765361930844405887[7] = 0;
   out_765361930844405887[8] = 0;
   out_765361930844405887[9] = 1;
   out_765361930844405887[10] = 0;
   out_765361930844405887[11] = 0;
   out_765361930844405887[12] = 0;
   out_765361930844405887[13] = 0;
   out_765361930844405887[14] = 0;
   out_765361930844405887[15] = 0;
   out_765361930844405887[16] = 0;
   out_765361930844405887[17] = 0;
   out_765361930844405887[18] = 0;
   out_765361930844405887[19] = 0;
   out_765361930844405887[20] = 0;
   out_765361930844405887[21] = 0;
   out_765361930844405887[22] = 0;
   out_765361930844405887[23] = 0;
   out_765361930844405887[24] = 0;
   out_765361930844405887[25] = 1;
   out_765361930844405887[26] = 0;
   out_765361930844405887[27] = 0;
   out_765361930844405887[28] = 1;
   out_765361930844405887[29] = 0;
   out_765361930844405887[30] = 0;
   out_765361930844405887[31] = 0;
   out_765361930844405887[32] = 0;
   out_765361930844405887[33] = 0;
   out_765361930844405887[34] = 0;
   out_765361930844405887[35] = 0;
   out_765361930844405887[36] = 0;
   out_765361930844405887[37] = 0;
   out_765361930844405887[38] = 0;
   out_765361930844405887[39] = 0;
   out_765361930844405887[40] = 0;
   out_765361930844405887[41] = 0;
   out_765361930844405887[42] = 0;
   out_765361930844405887[43] = 0;
   out_765361930844405887[44] = 1;
   out_765361930844405887[45] = 0;
   out_765361930844405887[46] = 0;
   out_765361930844405887[47] = 1;
   out_765361930844405887[48] = 0;
   out_765361930844405887[49] = 0;
   out_765361930844405887[50] = 0;
   out_765361930844405887[51] = 0;
   out_765361930844405887[52] = 0;
   out_765361930844405887[53] = 0;
}
void h_10(double *state, double *unused, double *out_1382662632166600931) {
   out_1382662632166600931[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1382662632166600931[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1382662632166600931[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_7163330446243745996) {
   out_7163330446243745996[0] = 0;
   out_7163330446243745996[1] = 9.8100000000000005*cos(state[1]);
   out_7163330446243745996[2] = 0;
   out_7163330446243745996[3] = 0;
   out_7163330446243745996[4] = -state[8];
   out_7163330446243745996[5] = state[7];
   out_7163330446243745996[6] = 0;
   out_7163330446243745996[7] = state[5];
   out_7163330446243745996[8] = -state[4];
   out_7163330446243745996[9] = 0;
   out_7163330446243745996[10] = 0;
   out_7163330446243745996[11] = 0;
   out_7163330446243745996[12] = 1;
   out_7163330446243745996[13] = 0;
   out_7163330446243745996[14] = 0;
   out_7163330446243745996[15] = 1;
   out_7163330446243745996[16] = 0;
   out_7163330446243745996[17] = 0;
   out_7163330446243745996[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_7163330446243745996[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_7163330446243745996[20] = 0;
   out_7163330446243745996[21] = state[8];
   out_7163330446243745996[22] = 0;
   out_7163330446243745996[23] = -state[6];
   out_7163330446243745996[24] = -state[5];
   out_7163330446243745996[25] = 0;
   out_7163330446243745996[26] = state[3];
   out_7163330446243745996[27] = 0;
   out_7163330446243745996[28] = 0;
   out_7163330446243745996[29] = 0;
   out_7163330446243745996[30] = 0;
   out_7163330446243745996[31] = 1;
   out_7163330446243745996[32] = 0;
   out_7163330446243745996[33] = 0;
   out_7163330446243745996[34] = 1;
   out_7163330446243745996[35] = 0;
   out_7163330446243745996[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_7163330446243745996[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_7163330446243745996[38] = 0;
   out_7163330446243745996[39] = -state[7];
   out_7163330446243745996[40] = state[6];
   out_7163330446243745996[41] = 0;
   out_7163330446243745996[42] = state[4];
   out_7163330446243745996[43] = -state[3];
   out_7163330446243745996[44] = 0;
   out_7163330446243745996[45] = 0;
   out_7163330446243745996[46] = 0;
   out_7163330446243745996[47] = 0;
   out_7163330446243745996[48] = 0;
   out_7163330446243745996[49] = 0;
   out_7163330446243745996[50] = 1;
   out_7163330446243745996[51] = 0;
   out_7163330446243745996[52] = 0;
   out_7163330446243745996[53] = 1;
}
void h_13(double *state, double *unused, double *out_2541361592117549432) {
   out_2541361592117549432[0] = state[3];
   out_2541361592117549432[1] = state[4];
   out_2541361592117549432[2] = state[5];
}
void H_13(double *state, double *unused, double *out_6845269277472295042) {
   out_6845269277472295042[0] = 0;
   out_6845269277472295042[1] = 0;
   out_6845269277472295042[2] = 0;
   out_6845269277472295042[3] = 1;
   out_6845269277472295042[4] = 0;
   out_6845269277472295042[5] = 0;
   out_6845269277472295042[6] = 0;
   out_6845269277472295042[7] = 0;
   out_6845269277472295042[8] = 0;
   out_6845269277472295042[9] = 0;
   out_6845269277472295042[10] = 0;
   out_6845269277472295042[11] = 0;
   out_6845269277472295042[12] = 0;
   out_6845269277472295042[13] = 0;
   out_6845269277472295042[14] = 0;
   out_6845269277472295042[15] = 0;
   out_6845269277472295042[16] = 0;
   out_6845269277472295042[17] = 0;
   out_6845269277472295042[18] = 0;
   out_6845269277472295042[19] = 0;
   out_6845269277472295042[20] = 0;
   out_6845269277472295042[21] = 0;
   out_6845269277472295042[22] = 1;
   out_6845269277472295042[23] = 0;
   out_6845269277472295042[24] = 0;
   out_6845269277472295042[25] = 0;
   out_6845269277472295042[26] = 0;
   out_6845269277472295042[27] = 0;
   out_6845269277472295042[28] = 0;
   out_6845269277472295042[29] = 0;
   out_6845269277472295042[30] = 0;
   out_6845269277472295042[31] = 0;
   out_6845269277472295042[32] = 0;
   out_6845269277472295042[33] = 0;
   out_6845269277472295042[34] = 0;
   out_6845269277472295042[35] = 0;
   out_6845269277472295042[36] = 0;
   out_6845269277472295042[37] = 0;
   out_6845269277472295042[38] = 0;
   out_6845269277472295042[39] = 0;
   out_6845269277472295042[40] = 0;
   out_6845269277472295042[41] = 1;
   out_6845269277472295042[42] = 0;
   out_6845269277472295042[43] = 0;
   out_6845269277472295042[44] = 0;
   out_6845269277472295042[45] = 0;
   out_6845269277472295042[46] = 0;
   out_6845269277472295042[47] = 0;
   out_6845269277472295042[48] = 0;
   out_6845269277472295042[49] = 0;
   out_6845269277472295042[50] = 0;
   out_6845269277472295042[51] = 0;
   out_6845269277472295042[52] = 0;
   out_6845269277472295042[53] = 0;
}
void h_14(double *state, double *unused, double *out_7831448483779933881) {
   out_7831448483779933881[0] = state[6];
   out_7831448483779933881[1] = state[7];
   out_7831448483779933881[2] = state[8];
}
void H_14(double *state, double *unused, double *out_3197878925495078642) {
   out_3197878925495078642[0] = 0;
   out_3197878925495078642[1] = 0;
   out_3197878925495078642[2] = 0;
   out_3197878925495078642[3] = 0;
   out_3197878925495078642[4] = 0;
   out_3197878925495078642[5] = 0;
   out_3197878925495078642[6] = 1;
   out_3197878925495078642[7] = 0;
   out_3197878925495078642[8] = 0;
   out_3197878925495078642[9] = 0;
   out_3197878925495078642[10] = 0;
   out_3197878925495078642[11] = 0;
   out_3197878925495078642[12] = 0;
   out_3197878925495078642[13] = 0;
   out_3197878925495078642[14] = 0;
   out_3197878925495078642[15] = 0;
   out_3197878925495078642[16] = 0;
   out_3197878925495078642[17] = 0;
   out_3197878925495078642[18] = 0;
   out_3197878925495078642[19] = 0;
   out_3197878925495078642[20] = 0;
   out_3197878925495078642[21] = 0;
   out_3197878925495078642[22] = 0;
   out_3197878925495078642[23] = 0;
   out_3197878925495078642[24] = 0;
   out_3197878925495078642[25] = 1;
   out_3197878925495078642[26] = 0;
   out_3197878925495078642[27] = 0;
   out_3197878925495078642[28] = 0;
   out_3197878925495078642[29] = 0;
   out_3197878925495078642[30] = 0;
   out_3197878925495078642[31] = 0;
   out_3197878925495078642[32] = 0;
   out_3197878925495078642[33] = 0;
   out_3197878925495078642[34] = 0;
   out_3197878925495078642[35] = 0;
   out_3197878925495078642[36] = 0;
   out_3197878925495078642[37] = 0;
   out_3197878925495078642[38] = 0;
   out_3197878925495078642[39] = 0;
   out_3197878925495078642[40] = 0;
   out_3197878925495078642[41] = 0;
   out_3197878925495078642[42] = 0;
   out_3197878925495078642[43] = 0;
   out_3197878925495078642[44] = 1;
   out_3197878925495078642[45] = 0;
   out_3197878925495078642[46] = 0;
   out_3197878925495078642[47] = 0;
   out_3197878925495078642[48] = 0;
   out_3197878925495078642[49] = 0;
   out_3197878925495078642[50] = 0;
   out_3197878925495078642[51] = 0;
   out_3197878925495078642[52] = 0;
   out_3197878925495078642[53] = 0;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_1193032129493573386) {
  err_fun(nom_x, delta_x, out_1193032129493573386);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_9047063765651434677) {
  inv_err_fun(nom_x, true_x, out_9047063765651434677);
}
void pose_H_mod_fun(double *state, double *out_5869386955511768033) {
  H_mod_fun(state, out_5869386955511768033);
}
void pose_f_fun(double *state, double dt, double *out_3944452115530839219) {
  f_fun(state,  dt, out_3944452115530839219);
}
void pose_F_fun(double *state, double dt, double *out_5657271950209135898) {
  F_fun(state,  dt, out_5657271950209135898);
}
void pose_h_4(double *state, double *unused, double *out_4679802583423284982) {
  h_4(state, unused, out_4679802583423284982);
}
void pose_H_4(double *state, double *unused, double *out_765361930844405887) {
  H_4(state, unused, out_765361930844405887);
}
void pose_h_10(double *state, double *unused, double *out_1382662632166600931) {
  h_10(state, unused, out_1382662632166600931);
}
void pose_H_10(double *state, double *unused, double *out_7163330446243745996) {
  H_10(state, unused, out_7163330446243745996);
}
void pose_h_13(double *state, double *unused, double *out_2541361592117549432) {
  h_13(state, unused, out_2541361592117549432);
}
void pose_H_13(double *state, double *unused, double *out_6845269277472295042) {
  H_13(state, unused, out_6845269277472295042);
}
void pose_h_14(double *state, double *unused, double *out_7831448483779933881) {
  h_14(state, unused, out_7831448483779933881);
}
void pose_H_14(double *state, double *unused, double *out_3197878925495078642) {
  H_14(state, unused, out_3197878925495078642);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
