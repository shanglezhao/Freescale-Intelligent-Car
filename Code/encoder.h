#ifndef _encoder_h
#define _encoder_h


void encoder_init(void);
void encoder_handler (void);
void init_encoder_data_queue();
float moving_average(int new_data,int j) ;

#endif
