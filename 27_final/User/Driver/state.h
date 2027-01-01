#ifndef __STATE_H
#define __STATE_H

typedef enum
{
	SAFE,
	UNSAFE
}Safety_enum;

typedef enum
{
	UNSAFE_BACK,
	UNSAFE_FRONT,
	TOTAL_SAFE,
	UNSAFE_MANUAL
}Unsafe_enum;

typedef enum
{
	WYH,
	INIT,
	MAIN_PROG,
	SUDDEN_PROG,
	UNSAFE_PROG,
	YAW_SWING_PROG,
	YAW_AIMING_PROG
}where_is_prog_enum;

#endif
