#pragma once
#include <algorithm>
#include <cmath>

namespace n_es::downhill
{
	// Local axes point down the rail and out over its exposed side.
	struct wish_t { float forward, out; };

	inline wish_t steer( float speed, float lateral, float gap, bool ground, float dt )
	{
		if ( ground ) {
			// Leave the walkable bevel before ground friction caps our speed.
			const float angle = std::clamp( .32f + .065f * gap - lateral * .004f, .14f, 1.15f );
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
