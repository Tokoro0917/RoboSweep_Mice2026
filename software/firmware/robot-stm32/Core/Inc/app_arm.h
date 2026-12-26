/*
 * app_arm.h
 *
 * アーム（サーボ 2 個）と吸引ファンの動作。
 * 動作を始める関数はすぐに戻り、arm_update() を main ループで呼び続けると
 * 決められた順番で進む。動いている間も走行などの処理は止まらない。
 */
#ifndef INC_APP_ARM_H_
#define INC_APP_ARM_H_

void arm_init(void);

/* main ループから呼び続ける */
void arm_update(void);

/* 動作を始める（動作中なら何もしないで 0 を返す） */
int arm_catch(void);   /* 下ろしてつかむ → ファン ON */
int arm_home(void);    /* ホームポジション → ファン OFF */
int arm_throw(void);   /* 投げる */
int arm_throw_home(void);   /* 投げてから、ホームポジションへ戻る（ファン OFF） */
int arm_scan(void);    /* ファンを止め、腕を上げて見回す姿勢にする（カメラが前を向く） */
int arm_look(void);    /* ボールを持ったまま（ファンはそのまま）見回す姿勢にする（つかめたかをカメラで確かめる） */
int arm_carry(void);   /* つかんだまま「構える」姿勢へ持ち上げる（ファンは ON のまま） */

int arm_wiggle(void);  /* つかむ姿勢のまま腕を少し上げ下げして、吸い付きやすくする（ファン ON）。つかむ姿勢でないときは 0 */

int arm_is_busy(void);

/* 決まった動作の角度のうち、サーボが動ける範囲（±150°）の外にあるものの数。0 でなければ ZERO の合わせ方を見直す */
int arm_out_of_range(void);

#endif /* INC_APP_ARM_H_ */
