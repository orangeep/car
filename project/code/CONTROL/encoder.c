#include "encoder.h"

void encoder_init(void)
{
    encoder_dir_init(ENCODER_LEFT_INDEX, ENCODER_LEFT_PULSE, ENCODER_LEFT_DIR);
    encoder_dir_init(ENCODER_RIGHT_INDEX, ENCODER_RIGHT_PULSE, ENCODER_RIGHT_DIR);
    encoder_clear_count(ENCODER_LEFT_INDEX);
    encoder_clear_count(ENCODER_RIGHT_INDEX);
}

int16_t encoder_get_left(void)
{
    return encoder_get_count(ENCODER_LEFT_INDEX);
}

int16_t encoder_get_right(void)
{
    return encoder_get_count(ENCODER_RIGHT_INDEX);
}
