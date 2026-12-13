#pragma once

#include "texturebug_wallstrafe.h"

namespace n_wall_climb::advanced
{
	// Horizontal coordinates relative to the selected wall. Positive closing
	// points into it, positive along follows the player's original direction.
	struct state_t {
		float gap, closing, along, z, vz;
		bool duck, ground, walk;
		float speed( ) const { return std::hypot( closing, along ); }
	};
	struct move_t {
		float into, along;
		bool duck, keys = false;
	};
	struct input_t {
		state_t start;
		float dt, accel, max_speed, ulp, min_z;
		bool duck, displacement, jump;
		float entry_speed = 0.f;
		float min_launch = 100.f;
	};
	struct result_t {
		move_t move{ };
		state_t end{ };
		bool valid = false, landed = false;
		int probes = 0;
	};

	// Distance still travelled toward the wall while turning into its tangent.
	// Each press is perpendicular to velocity, so the turn need not brake XY.
	inline float runout( float closing, float along, float turn, float dt )
	{
		float distance = 0.f;
		for ( int i = 0; i < 32 && closing > 0.f; ++i ) {
			const float scale = turn / std::hypot( closing, along );
			const float next = closing - along * scale;
			along += closing * scale;
			closing = next;
			distance += std::max( closing, 0.f ) * dt;
		}
		return distance;
	}

	// Leave four ticks for rounding and weaker-than-expected air presses.
	inline bool approach_due( const input_t& in )
	{
		const float turn = std::min( 30.f, in.accel * std::min( in.max_speed, in.duck ? 153.f : 450.f ) );
		const float buffer = std::max( 2.f, 4.f * in.dt * in.start.closing );
		return in.start.gap <= buffer + runout( in.start.closing, in.start.along, turn, in.dt );
	}

	// Every accepted move is simulated from the live start. The adapter can
	// stop the search at any point without discarding a verified result.
	template < class Predict >
	result_t search( const input_t& in, Predict predict )
	{
		const auto& s = in.start;
		const float speed = s.speed( );
		const float margin = in.displacement ? 0.f : std::max( 0.002f, 4.f * in.ulp );
		const auto crop = []( bool duck ) { return duck ? 0.34f : 1.f; };
		const auto cap = [ & ]( bool duck ) { return std::min( in.max_speed, 450.f * crop( duck ) ); };
		const float turn = std::min( 30.f, in.accel * cap( in.duck ) );
		const bool near_wall = s.gap <= 0.08f + std::max( s.closing, 0.f ) * in.dt;
		const bool catch_now = !s.ground && near_wall && s.vz <= 20.f;
		const int limit = catch_now ? 64 : ( in.jump ? 24 : 12 );
		result_t best;
		move_t tried[ 64 ];
		float best_cost = 0.f, best_speed = 0.f;
		bool done = false;
		const auto test = [ & ]( move_t m, bool recover = false ) {
			if ( done )
				return;
			for ( int i = 0; i < best.probes; ++i )
				if ( tried[ i ].keys == m.keys && tried[ i ].duck == m.duck && tried[ i ].into == m.into && tried[ i ].along == m.along )
					return;
			state_t q{ };
			if ( best.probes >= limit || !predict( m, q ) ) {
				done = true;
				return;
			}
			tried[ best.probes++ ] = m;
			const float xy = q.speed( );
			if ( !q.walk || !std::isfinite( xy ) || !std::isfinite( q.gap ) || ( s.along > 2.f && q.along <= 0.f ) ||
			     ( speed > 1.f && xy < 1.f ) || ( in.jump && ( q.ground || q.vz < in.min_launch ) ) )
				return;
			// Compare actual landing speeds too. A zero-speed seam pin or
			// a stance change onto a lower floor is never a successful climb.
			if ( q.ground ) {
				if ( s.ground || q.z < in.min_z || ( !m.keys && q.z < s.z - 10.f && in.duck && !m.duck ) )
					return;
			} else if ( m.duck != in.duck || q.gap < -in.ulp )
				return;
			const float remaining = std::max( 0.f, q.gap - margin );
			const float stop = runout( q.closing, std::max( 0.f, q.along ), turn, in.dt );
			// Prefer a close, stable park. A press that merely reaches the
			// plane with excess closing speed will clip on the following tick.
			float cost = remaining + 3.f * std::max( 0.f, stop - remaining );
			if ( q.gap < margin )
				cost += 0.05f;
			// Only spend room on an outward strafe while rising, with a
			// measured gain and enough acceleration to return next tick.
			if ( recover && q.vz > 0.f && xy > speed && q.along > s.along && q.gap > margin &&
			     q.gap <= 0.45f && ( q.gap - margin ) / in.dt - q.closing < turn )
				cost = -1.f;
			if ( q.ground )
				cost = 0.f;
			const bool keeps = xy + 0.05f >= speed, kept = best_speed + 0.05f >= speed;
			if ( best.valid ) {
				if ( keeps != kept ) {
					if ( !keeps )
						return;
				} else if ( !keeps && std::fabs( xy - best_speed ) > 0.05f ) {
					if ( xy < best_speed )
						return;
				} else if ( q.ground != best.landed ) {
					if ( !q.ground )
						return;
				} else if ( cost > best_cost + in.ulp || ( std::fabs( cost - best_cost ) <= in.ulp && xy <= best_speed ) )
					return;
			}
			best = { m, q, true, q.ground, best.probes };
			best_cost = cost;
			best_speed = xy;
		};
		test( { 0.f, 0.f, in.duck, true } );
		test( { 0.f, 0.f, in.duck } );
		if ( !in.jump && speed + 0.05f < in.entry_speed && s.vz > 75.f && s.along > 1.f && s.gap < 0.05f ) {
			const float swing = 0.45f * turn;
			const auto w = n_tb::wallstrafe::aligned_wish( s.closing, s.along, -swing - s.closing, cap( in.duck ), in.accel );
			if ( w.gain > 0.f )
				test( { w.into / crop( in.duck ), w.along / crop( in.duck ), in.duck }, true );
		}
		if ( speed > 1.f && s.closing > 0.f ) {
			for ( float f : { 1.f, 0.75f, 0.5f, 0.25f } ) {
				const float scale = f * turn / ( speed * in.accel * crop( in.duck ) );
				test( { -s.along * scale, s.closing * scale, in.duck } );
			}
		}
		const auto aim = [ & ]( float gap, bool duck ) {
			if ( done )
				return;
			const float delta = ( s.gap - gap ) / in.dt - s.closing;
			if ( delta == 0.f ) {
				test( { 0.f, 0.f, duck } );
				return;
			}
			const auto w = n_tb::wallstrafe::aligned_wish( s.closing, s.along, delta, cap( duck ), in.accel );
			if ( w.gain > 0.f )
				test( { w.into / crop( duck ), w.along / crop( duck ), duck } );
			const float press = std::max( std::fabs( delta ) / in.accel, std::copysign( 1.f, delta ) * ( s.closing + delta ) );
			test( { std::copysign( std::min( 450.f, press / crop( duck ) ), delta ), 0.f, duck } );
		};
		aim( margin + in.ulp, in.duck );
		if ( in.jump && !best.valid )
			for ( int i = 1; i <= 16 && !done; ++i )
				test( { -i / 16.f, 0.f, in.duck } );
		if ( !catch_now || done )
			return best;
		// Try both stances before spending time resolving narrow brush seams.
		for ( float gap : { 0.5f * in.ulp, 0.f, in.ulp, -in.ulp, 0.03125f } )
			for ( bool duck : { in.duck, !in.duck } )
				aim( gap, duck );
		if ( best.landed && best_speed >= speed )
			return best;
		const float unit = 0.03125f / ( in.accel * in.dt );
		test( { 0.f, 0.f, !in.duck } );
		for ( float f : { 0.1f, 0.4f, 1.f, 2.f, -0.1f, -0.4f } )
			for ( bool duck : { in.duck, !in.duck } )
				test( { f * unit / crop( duck ), 0.f, duck } );
		for ( float f = 0.0005f; f <= 0.05f && !done; f *= 1.5f )
			for ( bool duck : { in.duck, !in.duck } )
				test( { f * unit / crop( duck ), 0.f, duck } );
		return best;
	}
}
