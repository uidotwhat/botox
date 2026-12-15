#pragma once
#include "wall_climb_advanced.h"

namespace n_wall_climb::lip
{
	// Mirage Mid's sloping seam is only about .05 units wide along Y.
	// Each discrete fall height intersects it at a different point.
	constexpr float yaw = 179.42706f;
	constexpr float dt = 1.f / 64.f;
	inline bool in_region( float x, float y, float z )
	{
		return x >= -911.65f && x < -910.4f && y > -302.f && y < -282.f && z > -66.f && z < 22.f;
	}

	inline float at_height( float z ) { return -287.99f + ( z + 58.582f ) / .74f; }

	inline advanced::move_t guide( float x, float y, float z, float vx, float vy, float vz, float accel, float gravity )
	{
		// Avoid pinning on the flat portion above the displacement.
		const float gap = x + 911.44f - .01f * ( y + 288.f );
		const float close = std::clamp( ( gap - .045f ) / dt, -4.f, 15.f );
		const float forward = ( z > -33.f || vz > 0.f ) ? std::clamp( close + vx - .01f * vy, -30.f, 30.f ) / accel : .5f / accel;
		float desired = std::clamp( ( -288.f - y ) * 5.f, -25.f, 25.f );
		float best = 1.e6f;
		if ( vz <= 0.f ) {
			for ( int k = 1; k <= 32; ++k ) {
				const float t = k * dt;
				const float end = z + ( vz - .5f * gravity * t ) * t;
				if ( end < -65.f - .035f / k )
					break;
				if ( end > -57.6f + .035f / k )
					continue;
				const float target = at_height( end );
				const float speed = ( target - y ) / t;
				const float cost = std::fabs( speed - vy ) + .35f * std::fabs( speed ) + std::fabs( target + 288.f );
				if ( cost < best ) {
					best = cost;
					desired = speed;
				}
			}
		}
		float side = ( desired - vy ) / accel;
		// AirAccelerate also caps the step by wish speed minus current
		// projected speed. A weak press along existing travel can add zero.
		if ( std::fabs( vy ) > 15.f && side * vy > 0.f && std::fabs( side ) < std::fabs( desired ) )
			side = desired;
		return { forward, false, false, std::clamp( side, -440.f, 440.f ) };
	}
}
