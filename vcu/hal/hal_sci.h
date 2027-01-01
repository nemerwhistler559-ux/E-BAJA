/* hal_sci.h —— SCI1/SCI2 初始化与字节发送 */
#ifndef HAL_SCI_H
#define HAL_SCI_H

void Hal_Sci1_Init(void);
void Hal_Sci2_Init(void);
void send_sj(byte fs_sj);

#endif
