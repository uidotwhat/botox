#pragma once
#include <algorithm>
#include <cmath>

namespace n_es::downhill
{
	// Local axes point down the rail and out over its exposed side.
	struct wish_t { float forward, out; };

	// Between the ground probe and the end of a shallow sweep the valid
	// heights can span only a few hundredths. Correct distance along the
	// incline over several ticks instead of trying to brake at contact.
	inline bool settle( float speed, float lateral, float gap, float height, float vz, float slope,
	                    float gravity, float dt, float accel, wish_t& wish )
	{
		const float inside = std::min( .4f, 27.f * dt );
		const float floor = 2.f - .03125f * std::hypot( 1.f, slope );
		const float relative = vz + speed * slope;
		if ( slope < .1f || relative >= 0.f || gap < 0.f )
			return false;
		for ( int i = 5; i > 0; --i ) {
			const float t = i * dt;
			const float fall = ( gravity * ( t + .5f * dt ) - relative ) * dt;
			if ( fall >= 3.f || fall <= floor )
				continue;
			const float upper = fall * ( inside - .03125f ) / ( inside + .001f );
			if ( upper < floor + .01f )
				continue;
			const float target = floor + std::min( .10f, ( upper - floor ) * .5f );
			const float excess = height + ( relative - .5f * gravity * t ) * t - target;
			const float brake = excess / ( t * slope );
			const float side = ( gap - inside ) / t - lateral;
			if ( brake <= .001f || brake > 9.f || std::hypot( side, brake ) > 30.f )
				continue;
			wish = { -brake / accel, side / accel };
			return true;
		}
		return false;
	}

	inline wish_t approach( float speed, float lateral, float distance, float ticks, float dt, float accel )
	{
		// Coast just inside the edge for the final sweep. Earlier turns
		// accelerate perpendicular to travel so alignment keeps momentum.
		const float remaining = std::max( 1.f, std::floor( ticks ) );
		const float desired = distance / ( remaining * dt );
		const float total = std::hypot( speed, lateral );
		const float side = speed / total;
		float change = ( desired - lateral ) / side;
		if ( remaining > 5.f )
			change = std::copysign( 30.f, change );
		const float wish = std::clamp( change / accel, -450.f, 450.f );
		return { -lateral / total * wish, side * wish };
	}

	inline wish_t steer( float speed, float lateral, float gap, bool ground, float dt )
	{
		if ( ground ) {
			// Leave the walkable bevel before ground friction caps our speed.
			const float angle = std::clamp( .36f + .12f * gap - lateral * .002f, .14f, .78f );
			return { 450.f * std::cos( angle ), 450.f * std::sin( angle ) };
		}
		// Alternate air strafes around the outer edge. Accelerating across
		// the current velocity keeps the forward component on the return.
		const float target = std::clamp( ( gap + 1.25f ) / ( 3.f * dt ), -65.f, 65.f );
		const float sign = target > lateral ? 1.f : -1.f;
		const float total = std::max( 1.f, std::hypot( speed, lateral ) );
		return { -sign * 450.f * lateral / total, sign * 450.f * speed / total };
	}
}
