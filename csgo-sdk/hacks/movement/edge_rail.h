#pragma once
#include "edge_surf_core.h"
#include "edge_downhill.h"

namespace n_es
{
	struct rail_t {
		int cmd = -1;
		n_es::v3 down{}, out{};
		float boundary = 0.f, end = 0.f, slope = 0.f, height = 0.f;
	};

	template <class World>
	bool descend_rail( World& w, const n_es::in_t& in, int cmd, n_es::out_t& r )
	{
		using namespace n_es;
		static rail_t rail;
		const auto s = w.start( );
		if ( !s.walk || in.duck_key || ( s.ground && ( in.jump_exit || s.duck ) ) )
			return false;
		const auto dot = []( v3 a, v3 b ) { return a.x * b.x + a.y * b.y; };
		const auto hull = w.hull( false );
		const float offset = s.o.z + rail.slope * dot( s.o, rail.down ) - rail.height;
		if ( rail.cmd != cmd - 1 || dot( s.o, rail.down ) > rail.end || ( s.ground && std::fabs( offset ) > 1.f ) ||
		     ( !s.ground && offset > 0.f && offset < -s.v.z * w.dt + 2.f && dot( s.o, rail.out ) < rail.boundary ) ) {
			hit_t hit;
			const float depth = s.ground ? 10.f : std::clamp( -s.v.z * w.dt * 12.f, 64.f, 160.f );
			const auto slope_at = [&]( float x, float y, float top, float bottom ) {
				return w.trace( mk( x, y, top ), mk( x, y, bottom ), hull.mins, hull.maxs, hit ) &&
				       !hit.start_solid && !hit.moves && !hit.ladder && hit.n.z >= .7f && hit.n.z <= .99f;
			};
			// A running jump starts over the approach, often a full platform
			// away from the bevel. Search the descending arc before steering.
			bool ahead = false;
			const float xy = speed_xy( s.v );
			if ( !s.ground && xy > 150.f && w.pin < 0.f && s.v.z > -350.f ) {
				const float gravity = -2.f * w.pin / w.dt;
				const float first = std::max( .06f, 2.f * s.v.z / gravity - .06f );
				// Air strafes can put the projected centre just off the open side.
				// Try the centre first, then the two sides of the player's hull.
				for ( float side : { 0.f, 16.f, -16.f } ) {
					for ( int i = 0; i < 10; ++i ) {
						const float t = first + i * .06f;
						const float reach = t * ( 1.f + .5f * ( std::sqrt( 1.f + 900.f * t / ( w.dt * xy * xy ) ) - 1.f ) );
						const float z = s.o.z + t * ( s.v.z - .5f * gravity * t );
						if ( !slope_at( s.o.x + reach * s.v.x - side * s.v.y / xy,
						                s.o.y + reach * s.v.y + side * s.v.x / xy, z + 10.f, z - 48.f ) ||
						     dot( s.v, hit.n ) <= .94f * xy * speed_xy( hit.n ) )
							continue;
						// Prefer a landing over the next stair seen high above the arc.
						const float closing = gravity * t - s.v.z - dot( s.v, hit.n ) / hit.n.z;
						if ( closing < 0.f || z - hit.end.z > 10.f + .09f * closing )
							continue;
						ahead = true;
						break;
					}
					if ( ahead )
						break;
				}
			}
			if ( !ahead && ( s.v.z > 0.f || s.duck || !slope_at( s.o.x, s.o.y, s.o.z + 2.f, s.o.z - depth ) ) )
				return false;
			const float length = speed_xy( hit.n );
			if ( length < .1f )
				return false;
			const v3 down = mk( hit.n.x / length, hit.n.y / length, 0.f );
			// A diagonal approach can project onto the opposite trim. Search
			// from the player's side if the same plane reaches that far.
			if ( ahead ) {
				const v3 across = mk( -down.y, down.x, 0.f );
				const float drift = dot( s.o, across ) - dot( hit.end, across );
				if ( std::fabs( drift ) > 1.f ) {
					const auto original = hit;
					if ( !slope_at( hit.end.x + drift * across.x, hit.end.y + drift * across.y,
					                hit.end.z + 2.f, hit.end.z - 2.f ) ||
					     std::fabs( hit.end.z - original.end.z ) > .1f ||
					     dot( hit.n, original.n ) + hit.n.z * original.n.z < .9999f )
						hit = original;
				}
			}
			// A stair trim has a free side. A broad ramp must stay manual.
			bool found = false;
			float nearest = 33.f;
			for ( float sign : { 1.f, -1.f } ) {
				const v3 out = mk( -sign * down.y, sign * down.x, 0.f );
				const auto drop = [ & ]( float dist ) {
					const float x = hit.end.x + dist * out.x, y = hit.end.y + dist * out.y;
					hit_t side;
					return !w.trace( mk( x, y, hit.end.z + 3.f ), mk( x, y, hit.end.z - 8.f ), hull.mins, hull.maxs, side ) && !side.start_solid;
				};
				if ( !drop( 32.f ) )
					continue;
				float lo = 0.f, hi = 32.f;
				for ( int i = 0; i < 18; ++i ) {
					const float mid = ( lo + hi ) * .5f;
					( drop( mid ) ? hi : lo ) = mid;
				}
				const float distance = dot( hit.end, out ) + lo - dot( s.o, out );
				if ( distance < -8.f || std::fabs( distance ) >= nearest )
					continue;
				nearest = std::fabs( distance );
				const float slope = length / hit.n.z;
				rail = { -1, down, out, dot( hit.end, out ) + lo, dot( hit.end, down ) + 192.f,
				         slope, hit.end.z + slope * dot( hit.end, down ) };
				found = true;
			}
			if ( !found )
				return false;
		}
		const float gap = rail.boundary - dot( s.o, rail.out );
		const float speed = dot( s.v, rail.down );
		if ( speed < -1.f || gap < -8.f || gap > 32.f || ( s.ground && gap < -.1f ) ||
		     ( in.keys && in.wx * rail.down.x + in.wy * rail.down.y < -100.f ) )
			return false;
		// Touch the slope before crossing its exposed side. Leaving too
		// early misses the deflection, too late puts the hull on ground.
		// During an automatic crouch jump the smaller hull raises the feet.
		// Plan for the standing hull that will reach the ramp on release.
		const float lift = s.duck ? .5f * ( hull.maxs.z - w.hull( true ).maxs.z ) : 0.f;
		const float height = s.o.z - lift + rail.slope * dot( s.o, rail.down ) - rail.height;
		const float fall = -( s.v.z + w.pin + speed * rail.slope ) * w.dt;
		if ( !s.ground && speed > 150.f && gap >= -4.f && w.pin < 0.f && w.k_acc > 0.f ) {
			// A perpendicular 30 u/s air step also moves the predicted
			// contact farther down the incline. Account for that during ascent.
			const float g = -2.f * w.pin / w.dt;
			const float gain = 450.f / ( speed * w.dt );
			const float gravity = std::max( .75f * g, g - gain * rail.slope );
			const float vz = s.v.z + speed * rail.slope;
			const float disc = vz * vz + 2.f * gravity * height;
			const float ticks = ( vz + std::sqrt( std::max( disc, 0.f ) ) ) / ( gravity * w.dt );
			if ( disc >= 0.f && ticks > 1.f && w.sims_left( ) > 1 ) {
				// A shallow sweep needs room to hit the slope before the hull
				// clears its side. Leave at most one air acceleration step.
				const float impact_fall = fall + std::floor( ticks ) * g * w.dt * w.dt;
				const bool late = ticks < 3.f && ticks - std::floor( ticks ) > .78f;
				const float hold = ( ticks < 6.f && impact_fall < 3.f ) || late ? std::min( .4f, 27.f * w.dt ) : .18f;
				const float lateral = dot( s.v, rail.out );
				// On long approaches get beside the rail before the apex.
				// Aim slightly inside until the last few air strafes.
				const bool approach = ticks > 5.f && rail.slope < .5f;
				auto wish = downhill::approach( speed, lateral, gap - ( approach ? 1.f : hold ),
				                                 approach ? 8.f : ticks, w.dt, w.k_acc );
				// Full strafes can move the impact past the last airborne tick.
				// Coast inside the trim when that would leave too little time
				// to clear the side. Reserve the final five ticks for the exit.
				if ( approach && ticks > 8.f && ticks < 33.f && gap > .5f && gap < 4.f && std::fabs( lateral ) < 32.f ) {
					const float n = std::floor( ticks - .35f );
					const float t = n * w.dt;
					const float air = ( n - 5.f ) * w.dt;
					const float next_fall = ( g * ( t + .5f * w.dt ) - vz ) * w.dt;
					const float sweep = height + ( vz - .5f * g * t ) * t + .5f * rail.slope * gain * air * air;
					if ( sweep > .67f * next_fall )
						wish = downhill::approach( speed, lateral, gap - 1.f, 4.f, w.dt, w.k_acc );
				}
				if ( !s.duck && ticks < 6.f && impact_fall < 3.f )
					downhill::settle( speed, lateral, gap, height, s.v.z, rail.slope, g, w.dt, w.k_acc, wish );
				const float x = wish.forward * rail.down.x + wish.out * rail.out.x;
				const float y = wish.forward * rail.down.y + wish.out * rail.out.y;
				const mv_t trial{ atan2f( y, x ) * k_rad, hypotf( x, y ) };
				w.reset( );
				const auto q = w.sim( trial );
				if ( q.walk && !q.ground && dot( q.v, rail.down ) > 0.f ) {
					rail.cmd = cmd;
					r = { true, false, trial, 'D' };
					return true;
				}
				w.reset( );
			}
		}
		if ( s.v.z > 0.f || s.duck )
			return false;
		if ( !s.ground && fall > .5f && height > 0.f && height <= 160.f ) {
			edge_t edge{};
			edge.n = rail.out;
			const bool crossing = height <= fall + .05f;
			// A shallow contact can give a small boost then ground on the next tick.
			// Rank exits by the downhill velocity that survives both ticks.
			float best = speed + 1.f;
			mv_t exit{};
			for ( float outside : { .001f, .01f, .03f, .08f, .15f, .25f, .4f } ) {
				if ( w.sims_left( ) < 2 )
					break;
				const float target = crossing ? -outside : .18f;
				const auto trial = press( w, edge, -dot( s.v, rail.out ), ( target - gap ) / w.dt, false );
				w.reset( );
				const auto q = w.sim( trial );
				if ( !crossing && q.walk && !q.ground ) {
					r = { true, false, trial, 'D' };
					rail.cmd = cmd;
					return true;
				}
				if ( !crossing )
					break;
				if ( !q.walk || q.ground || dot( q.v, rail.down ) <= best )
					continue;
				const auto next = w.sim( mv_t{} );
				const float retained = std::min( dot( q.v, rail.down ), dot( next.v, rail.down ) );
				// Prefer the smaller outward step when the gains only differ by rounding.
				const float improvement = best > speed + 1.f ? .1f : 0.f;
				if ( next.walk && !next.ground && retained > best + improvement ) {
					best = retained;
					exit = trial;
				}
			}
			w.reset( );
			if ( best > speed + 1.f ) {
				r = { true, false, exit, 'D' };
				rail.cmd = cmd;
				return true;
			}
		}
		const auto wish = downhill::steer( speed, dot( s.v, rail.out ), gap, s.ground, w.dt );
		const float x = wish.forward * rail.down.x + wish.out * rail.out.x;
		const float y = wish.forward * rail.down.y + wish.out * rail.out.y;
		const mv_t move{ atan2f( y, x ) * k_rad, hypotf( x, y ) };
		if ( w.sims_left( ) <= 0 )
			return false;
		const auto q = w.sim( move );
		if ( !q.walk || q.o.z > s.o.z + .1f || ( !s.ground && q.ground ) || dot( q.v, rail.down ) <= 0.f )
			return false;
		rail.cmd = cmd;
		r = { true, false, move, 'D' };
		return true;
	}
}
