#include "kalman.h"


Kalman kalman_Bow;

void Kalman_Set(Kalman* info)
{
  info->A = 1;
  info->H = 1;
  info->P = 10.0;
  info->Q = 1000.0;
  info->R = 100000.0;
  info->B = 0.1;
  info->u = 0;
  info->filterValue = 0;	
	info->detect_value = 0;
}


float predict_value = 0;
void Kalman_Update(Kalman* Kalman, float detect_value)
{
	predict_value = Kalman -> filterValue + Kalman -> B * Kalman -> u;
	Kalman -> detect_value = detect_value;
	Kalman -> P = Kalman -> P * Kalman -> A * Kalman -> A + Kalman -> Q;
	Kalman -> kalmanGain = Kalman -> P * Kalman -> H / (Kalman -> P * Kalman -> H * Kalman -> H + Kalman -> R);
	Kalman -> filterValue = predict_value + Kalman -> kalmanGain * (Kalman -> detect_value - predict_value);
	Kalman -> P = (1.0f - Kalman -> kalmanGain * Kalman -> H) * Kalman -> P;
}





//extern void kfinit(kf_t* kf, double nts, int pos_only)
//{
//    int i, j;

//    // ?????pos_only??m/n??
//    if (pos_only == 1 && kf->dimension == 15)
//    {
//        kf->m = 3;
//        kf->n = 15;
//    }
//    else if (pos_only == 1 && kf->dimension == 19)
//    {
//        kf->m = 3;
//        kf->n = 19;
//    }
//    else if (pos_only == 1 && kf->dimension == 30)
//    {
//        kf->m = 3;
//        kf->n = 30;
//    }
//    else if (pos_only == 0 && kf->dimension == 19)
//    {
//        kf->m = 6;
//        kf->n = 19;
//    }
//    else if (pos_only == 0 && kf->dimension == 15)
//    {
//        kf->m = 6;
//        kf->n = 15;
//    }
//    else if (pos_only == 0 && kf->dimension == 30)
//    {
//        kf->m = 6;
//        kf->n = 30;
//    }

//    // ???????
//    kf->nts = nts;
//    kf->s = 0;
//    kf->I = eye(kf->n);
//    kf->Kk = zeros(kf->n, kf->m);
//    kf->xk = zeros(kf->n, 1);
//    kf->Qk = mat(kf->n, kf->n);
//    kf->Gammak = eye(kf->n);  /* eq(B.14) */
//    
//    // ????????
//    kf->beta = 1;
//    kf->mount = 0;
//    kf->lamda = 1.5;
//    kf->rki = zeros(kf->m, 9999);
//    kf->ck = zeros(kf->m, kf->m);

//    // ??KF????b??
//    if (kf->type == 1)  /* Sage-Husa??????(?????) */
//    {
//        kf->b = 0.997;
//    }
//    else if (kf->type == 2) /* Sage-Husa??????(?????) */
//    {
//        kf->b = 0.995;
//        kf->lamda = 0.5;
//    }
//    else if (kf->type == 3) /* Sage-Husa??????(????) */
//    {
//        kf->b = 0.995;
//    }
//}

///* -----------------------------------------------------------------------------
//* ???????KF???
//* ??   : kf        I   KF?????
//*          imuerr    I   IMU???????
//*          nts       I   ????
//*          pos       I   ????[3]
//*          phi0      I   ?????[3]
//*          wvn       I   ????[3]
//* ??   : ?
//-----------------------------------------------------------------------------*/
//extern void avnkfinit(kf_t* kf, imuerr_t* imuerr, double nts, double* pos, double* phi0, double* wvn)
//{
//    int i, j;
//    double* wnie, * aswnie;
//    double* diq, * dip;
//    double* I;
//    eth_t eth;

//    // ??????????
//    eth.wnin = mat(3, 1);
//    eth.wnien = mat(3, 1);
//    eth.wnie = mat(3, 1);
//    eth.wnen = mat(3, 1);
//    eth.gn = mat(3, 1);
//    eth.gcc = mat(3, 1);
//    eth.RNh = 0.0;
//    eth.clRNh = 0.0;
//    eth.wie = OMGE;

//    // ??????
//    earth(&eth, pos);

//    // ???KF?????????
//    kf->nts = nts;
//    kf->s = 1;
//    kf->m = 3;
//    kf->n = 12;

//    // ???????
//    wnie = mat(3, 1);
//    diq = zeros(kf->n, 1);
//    dip = zeros(kf->n, 1);
//    aswnie = mat(3, 3);
//    matcpy(wnie, eth.wnie, 3, 1);

//    // ???KF??
//    kf->I = eye(kf->n);
//    kf->Kk = zeros(kf->n, kf->m);  //kalman-Gk
//    kf->xk = zeros(kf->n, 1);      //state vector
//    kf->Qk = mat(kf->n, kf->n);    //noise matrix
//    kf->Qt = zeros(kf->n, kf->n);  //
//    kf->Ft = zeros(kf->n, kf->n);
//    kf->Fk = zeros(kf->n, kf->n);
//    kf->Gammak = eye(kf->n);  /* eq(B.14) */

//    // ?????????Qt
//    diq[0] = imuerr->web[0] * imuerr->web[0];
//    diq[1] = imuerr->web[1] * imuerr->web[1];
//    diq[2] = imuerr->web[2] * imuerr->web[2];
//    diq[3] = imuerr->wdb[0] * imuerr->wdb[0];
//    diq[4] = imuerr->wdb[1] * imuerr->wdb[1];
//    diq[5] = imuerr->wdb[2] * imuerr->wdb[2];
//    for (int i = 0; i < kf->n; i++)
//    {
//        kf->Qt[i + i * kf->n] = diq[i];
//    }

//    // ???????Qk = Qt * nts
//    for (int m = 0; m < kf->n; m++)
//    {
//        for (int n = 0; n < kf->n; n++)
//        {
//            kf->Qk[m + n * kf->n] = kf->Qt[m + n * kf->n] * kf->nts;
//        }
//    }

//    // ?????????Rk
//    kf->Rk = zeros(kf->m, kf->m);
//    for (int i = 0; i < kf->m; i++)
//    {
//        kf->Rk[i + i * kf->m] = (wvn[i] * wvn[i]) / nts;
//    }

//    // ????????Pxk
//    kf->Pxk = zeros(kf->n, kf->n);
//    dip[0] = phi0[0] * phi0[0];
//    dip[1] = phi0[1] * phi0[1];
//    dip[2] = phi0[2] * phi0[2];
//    dip[3] = 1;
//    dip[4] = 1;
//    dip[5] = 1;
//    dip[6] = imuerr->eb[0] * imuerr->eb[0];
//    dip[7] = imuerr->eb[1] * imuerr->eb[1];
//    dip[8] = imuerr->eb[2] * imuerr->eb[2];
//    dip[9] = imuerr->db[0] * imuerr->db[0];
//    dip[10] = imuerr->db[1] * imuerr->db[1];
//    dip[11] = imuerr->db[2] * imuerr->db[2];
//    for (int i = 0; i < kf->n; i++)
//    {
//        kf->Pxk[i + i * kf->n] = dip[i];
//    }

//    // ?????????Ft
//    wnie[0] = -wnie[0];
//    wnie[1] = -wnie[1];
//    wnie[2] = -wnie[2];
//    aswnie = skew(wnie);
//    kf->Ft[0 + 0 * kf->n] = aswnie[0];
//    kf->Ft[0 + 1 * kf->n] = aswnie[3];
//    kf->Ft[0 + 2 * kf->n] = aswnie[6];
//    kf->Ft[1 + 0 * kf->n] = aswnie[1];
//    kf->Ft[1 + 1 * kf->n] = aswnie[4];
//    kf->Ft[1 + 2 * kf->n] = aswnie[7];
//    kf->Ft[2 + 0 * kf->n] = aswnie[2];
//    kf->Ft[2 + 1 * kf->n] = aswnie[5];
//    kf->Ft[2 + 2 * kf->n] = aswnie[8];

//    // ?????????Fk = I + Ft * nts
//    I = eye(kf->n);
//    for (int i = 0; i < kf->n; i++)
//    {
//        for (j = 0; j < kf->n; j++)
//        {
//            kf->Fk[i + j * kf->n] = kf->Ft[i + j * kf->n] * nts;
//        }
//    }
//    for (int m = 0; m < kf->n; m++)
//    {
//        for (int n = 0; n < kf->n; n++)
//        {
//            kf->Fk[m + n * kf->n] = I[m + n * kf->n] + kf->Fk[m + n * kf->n];  /* eq(2.5) */
//        }
//    }

//    // ???????Hk
//    kf->Hk = zeros(kf->m, kf->n);
//    kf->Hk[9] = 1;
//    kf->Hk[13] = 1;
//    kf->Hk[17] = 1;

//    // ??????
//    free(wnie);
//    free(diq);
//    free(dip);
//    free(aswnie);
//    free(I);
//    free(eth.wnin);
//    free(eth.wnien);
//    free(eth.wnie);
//    free(eth.wnen);
//    free(eth.gn);
//    free(eth.gcc);
//}

///* -----------------------------------------------------------------------------
//* ??????????????
//* ????: eq(B.1)
//* ??   : kf        I/O KF?????(??Ft??)
//*          ins       I   INS?????
//*          type      I   ????(1:??,2:??+??)
//* ??   : ?
//-----------------------------------------------------------------------------*/
//extern void estm(kf_t* kf, ins_t* ins, int type)
//{
//    double tl, secl, scl, f_RMh, f_RNh, f_clRNh, f_RMh2, f_RNh2;
//    double vE_clRNh, vE_RNh2, vN_RMh2;
//    double* vn, * Mp1, * Mp2, * Avn, * Awn;
//    double* Maa, * Mav, * Map, * Mva, * Mvv, * Mvp, * Mpv, * Mpp, * Ft, * Mp1a;
//    int i, j;
//    eth_t eth;

//    // ??????????
//    eth.wnin = mat(3, 1);
//    eth.wnien = mat(3, 1);
//    eth.wnie = mat(3, 1);
//    eth.wnen = mat(3, 1);
//    eth.gn = mat(3, 1);
//    eth.gcc = mat(3, 1);
//    eth.RNh = 0.0;
//    eth.clRNh = 0.0;
//    eth.tl = 0.0;
//    eth.cl = 0.0;
//    eth.sl = 0.0;
//    eth.sl2 = 0.0;

//    // ??????
//    if (type == 1)
//    {
//        eth.wie = OMGE;
//        ethupdate(&eth, ins->ethpos, ins->ethvn, 1);
//    }
//    else
//    {
//        eth.wie = -OMGE;
//        ethupdate(&eth, ins->ethpos, ins->ethvn, 2);
//    }

//    // ??????
//    tl = eth.tl;
//    secl = 1.0 / eth.cl;
//    f_RMh = 1.0 / eth.RMh;
//    f_RNh = 1.0 / eth.RNh;
//    f_clRNh = 1.0 / eth.clRNh;
//    f_RMh2 = f_RMh * f_RMh;
//    f_RNh2 = f_RNh * f_RNh;

//    // ???????
//    vn = mat(3, 1);
//    Ft = zeros(kf->dimension, kf->dimension);
//    Mp1 = zeros(3, 3);
//    Mp2 = zeros(3, 3);
//    Avn = zeros(3, 3);
//    Awn = zeros(3, 3);
//    Maa = zeros(3, 3);
//    Mav = zeros(3, 3);
//    Map = mat(3, 3);
//    Mva = zeros(3, 3);
//    Mvv = zeros(3, 3);
//    Mvp = zeros(3, 3);
//    Mpv = mat(3, 3);
//    Mpp = zeros(3, 3);
//    Mp1a = mat(3, 3);

//    // ??????
//    vn[0] = ins->vn[0];
//    vn[1] = ins->vn[1];
//    vn[2] = ins->vn[2];

//    // ??????
//    vE_clRNh = vn[0] * f_clRNh;
//    vE_RNh2 = vn[0] * f_RNh2;
//    vN_RMh2 = vn[1] * f_RMh2;

//    /* MP1 = [0,        0,  0
//    *        -eth.wnie(2), 0,  0
//    *         eth.wnie(1), 0,  0 ]
//    */
//    Mp1[1] = -eth.wnie[2];
//    Mp1[2] = eth.wnie[1];

//    /* MP2 = [0,              0,  vN_RMh2
//    *         0,              0, -vE_RNh2
//    *         vE_clRNh*secl, 0, -vE_RNh2*tl]
//    */
//    Mp2[2] = vE_clRNh * secl;
//    Mp2[6] = vN_RMh2;
//    Mp2[7] = -vE_RNh2;
//    Mp2[8] = -vE_RNh2 * tl;

//    /* Avn = [0,    -vn(2), vn(1)
//    *         vn(2), 0,    -vn(0)
//    *        -vn(1), vn(0), 0]
//    */
//    Avn[1] = vn[2];
//    Avn[2] = -vn[1];
//    Avn[3] = -vn[2];
//    Avn[5] = vn[0];
//    Avn[6] = vn[1];
//    Avn[7] = -vn[0];

//    /* Awn = [ 0,            -eth.wnien(2), eth.wnien(1)
//    *          eth.wnien(2),  0,           -eth.wnien(0)
//    *         -eth.wnien(1), eth.wnien(0),  0 ]
//    */
//    Awn[1] = eth.wnien[2];
//    Awn[2] = -eth.wnien[1];
//    Awn[3] = -eth.wnien[2];
//    Awn[5] = eth.wnien[0];
//    Awn[6] = eth.wnien[1];
//    Awn[7] = -eth.wnien[0];

//    /* eq(B.2)
//    * Maa = [  0,           eth.wnin(2), -eth.wnin(1)
//    *         -eth.wnin(2), 0,           eth.wnin(0)
//    *          eth.wnin(1),-eth.wnin(0), 0]
//    */
//    Maa[1] = -eth.wnin[2];
//    Maa[2] = eth.wnin[1];
//    Maa[3] = eth.wnin[2];
//    Maa[5] = -eth.wnin[0];
//    Maa[6] = -eth.wnin[1];
//    Maa[7] = eth.wnin[0];

//    /* eq(B.3)
//    * Mav = [  0,       -f_RMh, 0
//    *          f_RNh,    0,     0
//    *          f_RNh*tl, 0,     0 ]
//    */
//    Mav[1] = f_RNh;
//    Mav[2] = f_RNh * tl;
//    Mav[3] = -f_RMh;

//    // eq(B.4) Map = Mp1 + Mp2
//    Map[0] = Mp1[0] + Mp2[0];
//    Map[3] = Mp1[3] + Mp2[3];
//    Map[6] = Mp1[6] + Mp2[6];
//    Map[1] = Mp1[1] + Mp2[1];
//    Map[4] = Mp1[4] + Mp2[4];
//    Map[7] = Mp1[7] + Mp2[7];
//    Map[2] = Mp1[2] + Mp2[2];
//    Map[5] = Mp1[5] + Mp2[5];
//    Map[8] = Mp1[8] + Mp2[8];

//    /* eq(B.5)
//    * Mva = [  0,        -ins.fn(2), ins.fn(1)
//    *          ins.fn(2), 0,        -ins.fn(0)
//    *         -ins.fn(1), ins.fn(0), 0 ]
//    */
//    Mva[1] = ins->fn[2];
//    Mva[2] = -ins->fn[1];
//    Mva[3] = -ins->fn[2];
//    Mva[5] = ins->fn[0];
//    Mva[6] = ins->fn[1];
//    Mva[7] = -ins->fn[0];

//    // Mvv = Awn
//    Mvv[0] = Awn[0];
//    Mvv[3] = Awn[3];
//    Mvv[6] = Awn[6];
//    Mvv[1] = Awn[1];
//    Mvv[4] = Awn[4];
//    Mvv[7] = Awn[7];
//    Mvv[2] = Awn[2];
//    Mvv[5] = Awn[5];
//    Mvv[8] = Awn[8];

//    // eq(B.6) Mvv = Avn*Mav - Awn
//    matmul("NN", 3, 3, 3, 1.0, Avn, Mav, -1.0, Mvv);

//    // Mp1a = Mp1 + Map
//    Mp1a[0] = Mp1[0] + Map[0];
//    Mp1a[3] = Mp1[3] + Map[3];
//    Mp1a[6] = Mp1[6] + Map[6];
//    Mp1a[1] = Mp1[1] + Map[1];
//    Mp1a[4] = Mp1[4] + Map[4];
//    Mp1a[7] = Mp1[7] + Map[7];
//    Mp1a[2] = Mp1[2] + Map[2];
//    Mp1a[5] = Mp1[5] + Map[5];
//    Mp1a[8] = Mp1[8] + Map[8];

//    // eq(B.7) Mvp = Avn*(Mp1+Map)
//    matmul("NN", 3, 3, 3, 1.0, Avn, Mp1a, 0.0, Mvp);

//    // ??????
//    scl = eth.sl * eth.cl;
//    Mvp[2] = Mvp[2] - G0 * (5.27094E-3 * 2 + 2.32718E-5 * 4 * eth.sl2) * scl;
//    Mvp[8] = Mvp[8] + 3.086E-6;

//    /* eq(B.8)
//    * Mpv = [  0,       f_RMh, 0
//    *          f_clRNh, 0,     0
//    *          0,       0,     1 ]
//    */
//    Mpv[0] = ins->Mpv[0];
//    Mpv[3] = ins->Mpv[3];
//    Mpv[6] = ins->Mpv[6];
//    Mpv[1] = ins->Mpv[1];
//    Mpv[4] = ins->Mpv[4];
//    Mpv[7] = ins->Mpv[7];
//    Mpv[2] = ins->Mpv[2];
//    Mpv[5] = ins->Mpv[5];
//    Mpv[8] = ins->Mpv[8];

//    /* eq(B.9)
//    * Mpp = [  0,           0, -vN_RMh2
//    *          vE_clRNh*tl, 0, -vE_RNh2*secl
//    *          0,           0,  0]
//    */
//    Mpp[1] = vE_clRNh * tl;
//    Mpp[6] = -vN_RMh2;
//    Mpp[7] = -vE_RNh2 * secl;

//    // ??????Ft??
//    if (kf->dimension == 19)
//    {
//        /* ??????: fi(3) | dvn(3) | dpos(3) | eb(3) | db(3) | ??(4) */
//        Ft[0] = Maa[0]; Ft[19] = Maa[3]; Ft[38] = Maa[6]; Ft[57] = Mav[0]; Ft[76] = Mav[3]; Ft[95] = Mav[6]; Ft[114] = Map[0]; Ft[133] = Map[3]; Ft[152] = Map[6]; Ft[171] = -ins->Cnb[0]; Ft[190] = -ins->Cnb[3]; Ft[209] = -ins->Cnb[6]; Ft[228] = 0; Ft[247] = 0; Ft[266] = 0; Ft[285] = 0; Ft[304] = 0; Ft[323] = 0; Ft[342] = 0;
//        Ft[1] = Maa[1]; Ft[20] = Maa[4]; Ft[39] = Maa[7]; Ft[58] = Mav[1]; Ft[77] = Mav[4]; Ft[96] = Mav[7]; Ft[115] = Map[1]; Ft[134] = Map[4]; Ft[153] = Map[7]; Ft[172] = -ins->Cnb[1]; Ft[191] = -ins->Cnb[4]; Ft[210] = -ins->Cnb[7]; Ft[229] = 0; Ft[248] = 0; Ft[267] = 0; Ft[286] = 0; Ft[305] = 0; Ft[324] = 0; Ft[343] = 0;
//        Ft[2] = Maa[2]; Ft[21] = Maa[5]; Ft[40] = Maa[8]; Ft[59] = Mav[2]; Ft[78] = Mav[5]; Ft[97] = Mav[8]; Ft[116] = Map[2]; Ft[135] = Map[5]; Ft[154] = Map[8]; Ft[173] = -ins->Cnb[2]; Ft[192] = -ins->Cnb[5]; Ft[211] = -ins->Cnb[8]; Ft[230] = 0; Ft[249] = 0; Ft[268] = 0; Ft[287] = 0; Ft[306] = 0; Ft[325] = 0; Ft[344] = 0;
//        Ft[3] = Mva[0]; Ft[22] = Mva[3]; Ft[41] = Mva[6]; Ft[60] = Mvv[0]; Ft[79] = Mvv[3]; Ft[98] = Mvv[6]; Ft[117] = Mvp[0]; Ft[136] = Mvp[3]; Ft[155] = Mvp[6]; Ft[174] = 0; Ft[193] = 0; Ft[212] = 0; Ft[231] = ins->Cnb[0]; Ft[250] = ins->Cnb[3]; Ft[269] = ins->Cnb[6]; Ft[288] = 0; Ft[307] = 0; Ft[326] = 0; Ft[345] = 0;
//        Ft[4] = Mva[1]; Ft[23] = Mva[4]; Ft[42] = Mva[7]; Ft[61] = Mvv[1]; Ft[80] = Mvv[4]; Ft[99] = Mvv[7]; Ft[118] = Mvp[1]; Ft[137] = Mvp[4]; Ft[156] = Mvp[7]; Ft[175] = 0; Ft[194] = 0; Ft[213] = 0; Ft[232] = ins->Cnb[1]; Ft[251] = ins->Cnb[4]; Ft[270] = ins->Cnb[7]; Ft[289] = 0; Ft[308] = 0; Ft[327] = 0; Ft[346] = 0;
//        Ft[5] = Mva[2]; Ft[24] = Mva[5]; Ft[43] = Mva[8]; Ft[62] = Mvv[2]; Ft[81] = Mvv[5]; Ft[100] = Mvv[8]; Ft[119] = Mvp[2]; Ft[138] = Mvp[5]; Ft[157] = Mvp[8]; Ft[176] = 0; Ft[195] = 0; Ft[214] = 0; Ft[233] = ins->Cnb[2]; Ft[252] = ins->Cnb[5]; Ft[271] = ins->Cnb[8]; Ft[290] = 0; Ft[309] = 0; Ft[328] = 0; Ft[347] = 0;
//        Ft[6] = 0;      Ft[25] = 0;      Ft[44] = 0;      Ft[63] = Mpv[0]; Ft[82] = Mpv[3]; Ft[101] = Mpv[6]; Ft[120] = Mpp[0]; Ft[139] = Mpp[3]; Ft[158] = Mpp[6]; Ft[177] = 0; Ft[196] = 0; Ft[215] = 0; Ft[234] = 0; Ft[253] = 0; Ft[272] = 0; Ft[291] = 0; Ft[310] = 0; Ft[329] = 0; Ft[348] = 0;
//        Ft[7] = 0;      Ft[26] = 0;      Ft[45] = 0;      Ft[64] = Mpv[1]; Ft[83] = Mpv[4]; Ft[102] = Mpv[7]; Ft[121] = Mpp[1]; Ft[140] = Mpp[4]; Ft[159] = Mpp[7]; Ft[178] = 0; Ft[197] = 0; Ft[216] = 0; Ft[235] = 0; Ft[254] = 0; Ft[273] = 0; Ft[292] = 0; Ft[311] = 0; Ft[330] = 0; Ft[349] = 0;
//        Ft[8] = 0;      Ft[27] = 0;      Ft[46] = 0;      Ft[65] = Mpv[2]; Ft[84] = Mpv[5]; Ft[103] = Mpv[8]; Ft[122] = Mpp[2]; Ft[141] = Mpp[5]; Ft[160] = Mpp[8]; Ft[179] = 0; Ft[198] = 0; Ft[217] = 0; Ft[236] = 0; Ft[255] = 0; Ft[274] = 0; Ft[293] = 0; Ft[312] = 0; Ft[331] = 0; Ft[350] = 0;
//        Ft[9] = 0;      Ft[28] = 0;      Ft[47] = 0;      Ft[66] = 0;      Ft[85] = 0;      Ft[104] = 0;      Ft[123] = 0;      Ft[142] = 0;      Ft[161] = 0;      Ft[180] = -1.0 / ins->tauG[0]; Ft[199] = 0; Ft[218] = 0; Ft[237] = 0; Ft[256] = 0; Ft[275] = 0; Ft[294] = 0; Ft[313] = 0; Ft[332] = 0; Ft[351] = 0;
//        Ft[10] = 0;     Ft[29] = 0;      Ft[48] = 0;      Ft[67] = 0;      Ft[86] = 0;      Ft[105] = 0;      Ft[124] = 0;      Ft[143] = 0;      Ft[162] = 0;      Ft[181] = 0; Ft[200] = -1.0 / ins->tauG[1]; Ft[219] = 0; Ft[238] = 0; Ft[257] = 0; Ft[276] = 0; Ft[295] = 0; Ft[314] = 0; Ft[333] = 0; Ft[352] = 0;
//        Ft[11] = 0;     Ft[30] = 0;      Ft[49] = 0;      Ft[68] = 0;      Ft[87] = 0;      Ft[106] = 0;      Ft[125] = 0;      Ft[144] = 0;      Ft[163] = 0;      Ft[182] = 0; Ft[201] = 0; Ft[220] = -1.0 / ins->tauG[2]; Ft[239] = 0; Ft[258] = 0; Ft[277] = 0; Ft[296] = 0; Ft[315] = 0; Ft[334] = 0; Ft[353] = 0;
//        Ft[12] = 0;     Ft[31] = 0;      Ft[50] = 0;      Ft[69] = 0;      Ft[88] = 0;      Ft[107] = 0;      Ft[126] = 0;      Ft[145] = 0;      Ft[164] = 0;      Ft[183] = 0; Ft[202] = 0; Ft[221] = 0; Ft[240] = -1.0 / ins->tauA[0]; Ft[259] = 0; Ft[278] = 0; Ft[297] = 0; Ft[316] = 0; Ft[335] = 0; Ft[354] = 0;
//        Ft[13] = 0;     Ft[32] = 0;      Ft[51] = 0;      Ft[70] = 0;      Ft[89] = 0;      Ft[108] = 0;      Ft[127] = 0;      Ft[146] = 0;      Ft[165] = 0;      Ft[184] = 0; Ft[203] = 0; Ft[222] = 0; Ft[241] = 0; Ft[260] = -1.0 / ins->tauA[1]; Ft[279] = 0; Ft[298] = 0; Ft[317] = 0; Ft[336] = 0; Ft[355] = 0;
//        Ft[14] = 0;     Ft[33] = 0;      Ft[52] = 0;      Ft[71] = 0;      Ft[90] = 0;      Ft[109] = 0;      Ft[128] = 0;      Ft[147] = 0;      Ft[166] = 0;      Ft[185] = 0; Ft[204] = 0; Ft[223] = 0; Ft[242] = 0; Ft[261] = 0; Ft[280] = -1.0 / ins->tauA[2]; Ft[299] = 0; Ft[318] = 0; Ft[337] = 0; Ft[356] = 0;
//        Ft[15] = 0;     Ft[34] = 0;      Ft[53] = 0;      Ft[72] = 0;      Ft[91] = 0;      Ft[110] = 0;      Ft[129] = 0;      Ft[148] = 0;      Ft[167] = 0;      Ft[186] = 0; Ft[205] = 0; Ft[224] = 0; Ft[243] = 0; Ft[262] = 0; Ft[281] = 0; Ft[300] = 0; Ft[319] = 0; Ft[338] = 0; Ft[357] = 0;
//        Ft[16] = 0;     Ft[35] = 0;      Ft[54] = 0;      Ft[73] = 0;      Ft[92] = 0;      Ft[111] = 0;      Ft[130] = 0;      Ft[149] = 0;      Ft[168] = 0;      Ft[187] = 0; Ft[206] = 0; Ft[225] = 0; Ft[244] = 0; Ft[263] = 0; Ft[282] = 0; Ft[301] = 0; Ft[320] = 0; Ft[339] = 0; Ft[358] = 0;
//        Ft[17] = 0;     Ft[36] = 0;      Ft[55] = 0;      Ft[74] = 0;      Ft[93] = 0;      Ft[112] = 0;      Ft[131] = 0;      Ft[150] = 0;      Ft[169] = 0;      Ft[188] = 0; Ft[207] = 0; Ft[226] = 0; Ft[245] = 0; Ft[264] = 0; Ft[283] = 0; Ft[302] = 0; Ft[321] = 0; Ft[340] = 0; Ft[359] = 0;
//        Ft[18] = 0;     Ft[37] = 0;      Ft[56] = 0;      Ft[75] = 0;      Ft[94] = 0;      Ft[113] = 0;      Ft[132] = 0;      Ft[151] = 0;      Ft[170] = 0;      Ft[189] = 0; Ft[208] = 0; Ft[227] = 0; Ft[246] = 0; Ft[265] = 0; Ft[284] = 0; Ft[303] = 0; Ft[322] = 0; Ft[341] = 0; Ft[360] = 0;
//    }
//    else if (kf->dimension == 15)
//    {
//        /* ??????: fi(3) | dvn(3) | dpos(3) | eb(3) | db(3) */
//        Ft[0] = Maa[0]; Ft[15] = Maa[3]; Ft[30] = Maa[6]; Ft[45] = Mav[0]; Ft[60] = Mav[3]; Ft[75] = Mav[6]; Ft[90] = Map[0]; Ft[105] = Map[3]; Ft[120] = Map[6]; Ft[135] = -ins->Cnb[0]; Ft[150] = -ins->Cnb[3]; Ft[165] = -ins->Cnb[6]; Ft[180] = 0; Ft[195] = 0; Ft[210] = 0;
//        Ft[1] = Maa[1]; Ft[16] = Maa[4]; Ft[31] = Maa[7]; Ft[46] = Mav[1]; Ft[61] = Mav[4]; Ft[76] = Mav[7]; Ft[91] = Map[1]; Ft[106] = Map[4]; Ft[121] = Map[7]; Ft[136] = -ins->Cnb[1]; Ft[151] = -ins->Cnb[4]; Ft[166] = -ins->Cnb[7]; Ft[181] = 0; Ft[196] = 0; Ft[211] = 0;
//        Ft[2] = Maa[2]; Ft[17] = Maa[5]; Ft[32] = Maa[8]; Ft[47] = Mav[2]; Ft[62] = Mav[5]; Ft[77] = Mav[8]; Ft[92] = Map[2]; Ft[107] = Map[5]; Ft[122] = Map[8]; Ft[137] = -ins->Cnb[2]; Ft[152] = -ins->Cnb[5]; Ft[167] = -ins->Cnb[8]; Ft[182] = 0; Ft[197] = 0; Ft[212] = 0;
//        Ft[3] = Mva[0]; Ft[18] = Mva[3]; Ft[33] = Mva[6]; Ft[48] = Mvv[0]; Ft[63] = Mvv[3]; Ft[78] = Mvv[6]; Ft[93] = Mvp[0]; Ft[108] = Mvp[3]; Ft[123] = Mvp[6]; Ft[138] = 0; Ft[153] = 0; Ft[168] = 0; Ft[183] = ins->Cnb[0]; Ft[198] = ins->Cnb[3]; Ft[213] = ins->Cnb[6];
//        Ft[4] = Mva[1]; Ft[19] = Mva[4]; Ft[34] = Mva[7]; Ft[49] = Mvv[1]; Ft[64] = Mvv[4]; Ft[79] = Mvv[7]; Ft[94] = Mvp[1]; Ft[109] = Mvp[4]; Ft[124] = Mvp[7]; Ft[139] = 0; Ft[154] = 0; Ft[169] = 0; Ft[184] = ins->Cnb[1]; Ft[199] = ins->Cnb[4]; Ft[214] = ins->Cnb[7];
//        Ft[5] = Mva[2]; Ft[20] = Mva[5]; Ft[35] = Mva[8]; Ft[50] = Mvv[2]; Ft[65] = Mvv[5]; Ft[80] = Mvv[8]; Ft[95] = Mvp[2]; Ft[110] = Mvp[5]; Ft[125] = Mvp[8]; Ft[140] = 0; Ft[155] = 0; Ft[170] = 0; Ft[185] = ins->Cnb[2]; Ft[200] = ins->Cnb[5]; Ft[215] = ins->Cnb[8];
//        Ft[6] = 0;      Ft[21] = 0;      Ft[36] = 0;      Ft[51] = Mpv[0]; Ft[66] = Mpv[3]; Ft[81] = Mpv[6]; Ft[96] = Mpp[0]; Ft[111] = Mpp[3]; Ft[126] = Mpp[6]; Ft[141] = 0; Ft[156] = 0; Ft[171] = 0; Ft[186] = 0; Ft[201] = 0; Ft[216] = 0;
//        Ft[7] = 0;      Ft[22] = 0;      Ft[37] = 0;      Ft[52] = Mpv[1]; Ft[67] = Mpv[4]; Ft[82] = Mpv[7]; Ft[97] = Mpp[1]; Ft[112] = Mpp[4]; Ft[127] = Mpp[7]; Ft[142] = 0; Ft[157] = 0; Ft[172] = 0; Ft[187] = 0; Ft[202] = 0; Ft[217] = 0;
//        Ft[8] = 0;      Ft[23] = 0;      Ft[38] = 0;      Ft[53] = Mpv[2]; Ft[68] = Mpv[5]; Ft[83] = Mpv[8]; Ft[98] = Mpp[2]; Ft[113] = Mpp[5]; Ft[128] = Mpp[8]; Ft[143] = 0; Ft[158] = 0; Ft[173] = 0; Ft[188] = 0; Ft[203] = 0; Ft[218] = 0;
//        Ft[9] = 0;      Ft[24] = 0;      Ft[39] = 0;      Ft[54] = 0;      Ft[69] = 0;      Ft[84] = 0;      Ft[99] = 0;      Ft[114] = 0;      Ft[129] = 0;      Ft[144] = -1.0 / ins->tauG[0]; Ft[159] = 0; Ft[174] = 0; Ft[189] = 0; Ft[204] = 0; Ft[219] = 0;
//        Ft[10] = 0;     Ft[25] = 0;      Ft[40] = 0;      Ft[55] = 0;      Ft[70] = 0;      Ft[85] = 0;      Ft[100] = 0;     Ft[115] = 0;      Ft[130] = 0;      Ft[145] = 0; Ft[160] = -1.0 / ins->tauG[1]; Ft[175] = 0; Ft[190] = 0; Ft[205] = 0; Ft[220] = 0;
//        Ft[11] = 0;     Ft[26] = 0;      Ft[41] = 0;      Ft[56] = 0;      Ft[71] = 0;      Ft[86] = 0;      Ft[101] = 0;     Ft[116] = 0;      Ft[131] = 0;      Ft[146] = 0; Ft[161] = 0; Ft[176] = -1.0 / ins->tauG[2]; Ft[191] = 0; Ft[206] = 0; Ft[221] = 0;
//        Ft[12] = 0;     Ft[27] = 0;      Ft[42] = 0;      Ft[57] = 0;      Ft[72] = 0;      Ft[87] = 0;      Ft[102] = 0;     Ft[117] = 0;      Ft[132] = 0;      Ft[147] = 0; Ft[162] = 0; Ft[177] = 0; Ft[192] = -1.0 / ins->tauA[0]; Ft[207] = 0; Ft[222] = 0;
//        Ft[13] = 0;     Ft[28] = 0;      Ft[43] = 0;      Ft[58] = 0;      Ft[73] = 0;      Ft[88] = 0;      Ft[103] = 0;     Ft[118] = 0;      Ft[133] = 0;      Ft[148] = 0; Ft[163] = 0; Ft[178] = 0; Ft[193] = 0; Ft[208] = -1.0 / ins->tauA[1]; Ft[223] = 0;
//        Ft[14] = 0;     Ft[29] = 0;      Ft[44] = 0;      Ft[59] = 0;      Ft[74] = 0;      Ft[89] = 0;      Ft[104] = 0;     Ft[119] = 0;      Ft[134] = 0;      Ft[149] = 0; Ft[164] = 0; Ft[179] = 0; Ft[194] = 0; Ft[209] = 0; Ft[224] = -1.0 / ins->tauA[2];
//    }
//    else if (kf->dimension == 30)
//    {
//        /* ??????: fi(3) | dvn(3) | dpos(3) | eb(3) | db(3) | Kg(9) | Ka(6) */
//        Ft[0] = Maa[0]; Ft[30] = Maa[3]; Ft[60] = Maa[6]; Ft[90] = Mav[0]; Ft[120] = Mav[3]; Ft[150] = Mav[6]; Ft[180] = Map[0]; Ft[210] = Map[3]; Ft[240] = Map[6]; Ft[270] = -ins->Cnb[0]; Ft[300] = -ins->Cnb[3]; Ft[330] = -ins->Cnb[6]; Ft[360] = 0; Ft[390] = 0; Ft[420] = 0; Ft[450] = -ins->wib[0] * ins->Cnb[0]; Ft[480] = -ins->wib[0] * ins->Cnb[3]; Ft[510] = -ins->wib[0] * ins->Cnb[6]; Ft[540] = -ins->wib[1] * ins->Cnb[0]; Ft[570] = -ins->wib[1] * ins->Cnb[3]; Ft[600] = -ins->wib[1] * ins->Cnb[6]; Ft[630] = -ins->wib[2] * ins->Cnb[0]; Ft[660] = -ins->wib[2] * ins->Cnb[3]; Ft[690] = -ins->wib[2] * ins->Cnb[6]; Ft[720] = 0; Ft[750] = 0; Ft[780] = 0; Ft[810] = 0; Ft[840] = 0; Ft[870] = 0;
//        Ft[1] = Maa[1]; Ft[31] = Maa[4]; Ft[61] = Maa[7]; Ft[91] = Mav[1]; Ft[121] = Mav[4]; Ft[151] = Mav[7]; Ft[181] = Map[1]; Ft[211] = Map[4]; Ft[241] = Map[7]; Ft[271] = -ins->Cnb[1]; Ft[301] = -ins->Cnb[4]; Ft[331] = -ins->Cnb[7]; Ft[361] = 0; Ft[391] = 0; Ft[421] = 0; Ft[451] = -ins->wib[0] * ins->Cnb[1]; Ft[481] = -ins->wib[0] * ins->Cnb[4]; Ft[511] = -ins->wib[0] * ins->Cnb[7]; Ft[541] = -ins->wib[1] * ins->Cnb[1]; Ft[571] = -ins->wib[1] * ins->Cnb[4]; Ft[601] = -ins->wib[1] * ins->Cnb[7]; Ft[631] = -ins->wib[2] * ins->Cnb[1]; Ft[661] = -ins->wib[2] * ins->Cnb[4]; Ft[691] = -ins->wib[2] * ins->Cnb[7]; Ft[721] = 0; Ft[751] = 0; Ft[781] = 0; Ft[811] = 0; Ft[841] = 0; Ft[871] = 0;
//        Ft[2] = Maa[2]; Ft[32] = Maa[5]; Ft[62] = Maa[8]; Ft[92] = Mav[2]; Ft[122] = Mav[5]; Ft[152] = Mav[8]; Ft[182] = Map[2]; Ft[212] = Map[5]; Ft[242] = Map[8]; Ft[272] = -ins->Cnb[2]; Ft[302] = -ins->Cnb[5]; Ft[332] = -ins->Cnb[8]; Ft[362] = 0; Ft[392] = 0; Ft[422] = 0; Ft[452] = -ins->wib[0] * ins->Cnb[2]; Ft[482] = -ins->wib[0] * ins->Cnb[5]; Ft[512] = -ins->wib[0] * ins->Cnb[8]; Ft[542] = -ins->wib[1] * ins->Cnb[2]; Ft[572] = -ins->wib[1] * ins->Cnb[5]; Ft[602] = -ins->wib[1] * ins->Cnb[8]; Ft[632] = -ins->wib[2] * ins->Cnb[2]; Ft[662] = -ins->wib[2] * ins->Cnb[5]; Ft[692] = -ins->wib[2] * ins->Cnb[8]; Ft[722] = 0; Ft[752] = 0; Ft[782] = 0; Ft[812] = 0; Ft[842] = 0; Ft[872] = 0;
//        Ft[3] = Mva[0]; Ft[33] = Mva[3]; Ft[63] = Mva[6]; Ft[93] = Mvv[0]; Ft[123] = Mvv[3]; Ft[153] = Mvv[6]; Ft[183] = Mvp[0]; Ft[213] = Mvp[3]; Ft[243] = Mvp[6]; Ft[273] = 0; Ft[303] = 0; Ft[333] = 0; Ft[363] = ins->Cnb[0]; Ft[393] = ins->Cnb[3]; Ft[423] = ins->Cnb[6]; Ft[453] = 0; Ft[483] = 0; Ft[513] = 0; Ft[543] = 0; Ft[573] = 0; Ft[603] = 0; Ft[633] = 0; Ft[663] = 0; Ft[693] = 0; Ft[723] = -ins->fb[0] * ins->Cnb[0]; Ft[753] = -ins->fb[0] * ins->Cnb[3]; Ft[783] = -ins->fb[0] * ins->Cnb[6]; Ft[813] = -ins->fb[1] * ins->Cnb[3]; Ft[843] = -ins->fb[1] * ins->Cnb[6]; Ft[873] = -ins->fb[2] * ins->Cnb[6];
//        Ft[4] = Mva[1]; Ft[34] = Mva[4]; Ft[64] = Mva[7]; Ft[94] = Mvv[1]; Ft[124] = Mvv[4]; Ft[154] = Mvv[7]; Ft[184] = Mvp[1]; Ft[214] = Mvp[4]; Ft[244] = Mvp[7]; Ft[274] = 0; Ft[304] = 0; Ft[334] = 0; Ft[364] = ins->Cnb[1]; Ft[394] = ins->Cnb[4]; Ft[424] = ins->Cnb[7]; Ft[454] = 0; Ft[484] = 0; Ft[514] = 0; Ft[544] = 0; Ft[574] = 0; Ft[604] = 0; Ft[634] = 0; Ft[664] = 0; Ft[694] = 0; Ft[724] = -ins->fb[0] * ins->Cnb[1]; Ft[754] = -ins->fb[0] * ins->Cnb[4]; Ft[784] = -ins->fb[0] * ins->Cnb[7]; Ft[814] = -ins->fb[1] * ins->Cnb[4]; Ft[844] = -ins->fb[1] * ins->Cnb[7]; Ft[874] = -ins->fb[2] * ins->Cnb[7];
//        Ft[5] = Mva[2]; Ft[35] = Mva[5]; Ft[65] = Mva[8]; Ft[95] = Mvv[2]; Ft[125] = Mvv[5]; Ft[155] = Mvv[8]; Ft[185] = Mvp[2]; Ft[215] = Mvp[5]; Ft[245] = Mvp[8]; Ft[275] = 0; Ft[305] = 0; Ft[335] = 0; Ft[365] = ins->Cnb[2]; Ft[395] = ins->Cnb[5]; Ft[425] = ins->Cnb[8]; Ft[455] = 0; Ft[485] = 0; Ft[515] = 0; Ft[545] = 0; Ft[575] = 0; Ft[605] = 0; Ft[635] = 0; Ft[665] = 0; Ft[695] = 0; Ft[725] = -ins->fb[0] * ins->Cnb[2]; Ft[755] = -ins->fb[0] * ins->Cnb[5]; Ft[785] = -ins->fb[0] * ins->Cnb[8]; Ft[815] = -ins->fb[1] * ins->Cnb[5]; Ft[845] = -ins->fb[1] * ins->Cnb[8]; Ft[875] = -ins->fb[2] * ins->Cnb[8];
//        Ft[6] = 0;      Ft[36] = 0;      Ft[66] = 0;      Ft[96] = Mpv[0]; Ft[126] = Mpv[3]; Ft[156] = Mpv[6]; Ft[186] = Mpp[0]; Ft[216] = Mpp[3]; Ft[246] = Mpp[6]; Ft[276] = 0; Ft[306] = 0; Ft[336] = 0; Ft[366] = 0; Ft[396] = 0; Ft[426] = 0; Ft[456] = 0; Ft[486] = 0; Ft[516] = 0; Ft[546] = 0; Ft[576] = 0; Ft[606] = 0; Ft[636] = 0; Ft[666] = 0; Ft[696] = 0; Ft[726] = 0; Ft[756] = 0; Ft[786] = 0; Ft[816] = 0; Ft[846] = 0; Ft[876] = 0;
//        Ft[7] = 0;      Ft[37] = 0;      Ft[67] = 0;      Ft[97] = Mpv[1]; Ft[127] = Mpv[4]; Ft[157] = Mpv[7]; Ft[187] = Mpp[1]; Ft[217] = Mpp[4]; Ft[247] = Mpp[7]; Ft[277] = 0; Ft[307] = 0; Ft[337] = 0; Ft[367] = 0; Ft[397] = 0; Ft[427] = 0; Ft[457] = 0; Ft[487] = 0; Ft[517] = 0; Ft[547] = 0; Ft[577] = 0; Ft[607] = 0; Ft[637] = 0; Ft[667] = 0; Ft[697] = 0; Ft[727] = 0; Ft[757] = 0; Ft[787] = 0; Ft[817] = 0; Ft[847] = 0; Ft[877] = 0;
//        Ft[8] = 0;      Ft[38] = 0;      Ft[68] = 0;      Ft[98] = Mpv[2]; Ft[128] = Mpv[5]; Ft[158] = Mpv[8]; Ft[188] = Mpp[2]; Ft[218] = Mpp[5]; Ft[248] = Mpp[8]; Ft[278] = 0; Ft[308] = 0; Ft[338] = 0; Ft[368] = 0; Ft[398] = 0; Ft[428] = 0; Ft[458] = 0; Ft[488] = 0; Ft[518] = 0; Ft[548] = 0; Ft[578] = 0; Ft[608] = 0; Ft[638] = 0; Ft[668] = 0; Ft[698] = 0; Ft[728] = 0; Ft[758] = 0; Ft[788] = 0; Ft[818] = 0; Ft[848] = 0; Ft[878] = 0;
//        Ft[9] = 0;      Ft[39] = 0;      Ft[69] = 0;      Ft[99] = 0;      Ft[129] = 0;      Ft[159] = 0;      Ft[189] = 0;      Ft[219] = 0;      Ft[249] = 0;      Ft[279] = -1.0 / ins->tauG[0]; Ft[309] = 0; Ft[339] = 0; Ft[369] = 0; Ft[399] = 0; Ft[429] = 0; Ft[459] = 0; Ft[489] = 0; Ft[519] = 0; Ft[549] = 0; Ft[579] = 0; Ft[609] = 0; Ft[639] = 0; Ft[669] = 0; Ft[699] = 0; Ft[729] = 0; Ft[759] = 0; Ft[789] = 0; Ft[819] = 0; Ft[849] =