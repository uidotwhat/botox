#pragma once

#include <algorithm>
#include <cmath>

namespace n_wall_climb::advanced
{
	// A neutral jump can pin a running player at the angled Mirage seam.
	// Test this small outward wish before the fractional launch probes.
	constexpr float launch_relief = -1.f;
	// Positive closing points into the wall. A running catch can trim a
	// fraction of a unit of speed to reach a different float on the seam.
	struct state_t {
		float gap, closing, along, z, vz;
		bool duck, ground, walk;
		float x = 0.f, y = 0.f;
		bool pinned = false;
		float speed( ) const { return std::hypot( closing, along ); }
	};
	struct move_t {
		float into;
		bool duck, keys = false;
		float side = 0.f;
	};
	struct input_t {
		state_t start;
		float dt, accel, ulp, min_z;
		bool duck, displacement, jump;
		float min_launch = 100.f;
		bool planned = false;
		move_t next{ };
		const move_t* learned = nullptr;
		float learned_gap = -1.f;
		float landing_gap = -1.f;
		bool steer = false;
		bool free_move = false;
		float half_gravity = 6.25f;
		bool relaunch = false;
		float slope = 0.f;
		float user_into = 0.f, user_along = 0.f;
		bool align = false;
		float target_side = 0.f, target_gap = 0.f;
		bool approach = false;
		float target_height = 0.f;
	};
	struct result_t {
		move_t move{ };
		state_t end{ };
		bool valid = false, landed = false;
		int probes = 0;
		bool setup = false;
		move_t next{ };
	};

	inline bool near_face( float gap, float closing, float dt, bool pressing = false )
	{
		// Allow a short approach from rest only on a deliberate press.
		const float reach = pressing ? 2.f : 0.08f;
		return gap >= -0.05f && gap <= reach + std::max( 0.f, closing ) * dt * 2.f;
	}

	inline bool can_land( const input_t& in, const state_t& q )
	{
		if ( !q.walk || !q.ground || q.z < in.min_z || !std::isfinite( q.speed( ) ) )
			return false;
		// Hitting the wall head-on can legitimately leave no horizontal
		// velocity. Reject stops and reversals on a running pass.
		// During a slow correction, a stance change can ground and stop
		// the hull on the edge before reaching the saved foothold.
		if ( in.align && std::fabs( in.start.along ) <= ( in.approach ? 32.f : 18.f ) )
			return std::fabs( in.target_side ) <= .125f || std::fabs( in.start.along ) <= 2.f || q.along * in.start.along > 0.f;
		return std::fabs( in.start.along ) <= 2.f || ( q.along * in.start.along > 0.f &&
		       ( std::fabs( in.start.along ) < 200.f || std::fabs( q.along ) >= .99f * std::fabs( in.start.along ) ) );
	}

	inline bool side_request( const input_t& in )
	{
		// Looking slightly off-normal while holding forward is common.
		// Near a vertical wall a few degrees of yaw produces a lateral
		// component even with only forward held. Keep actual strafe keys free.
		const float tolerance = in.displacement && std::fabs( in.start.along ) <= 32.f ? .1f : .03f;
		return std::fabs( in.user_along ) > std::max( 1.f, tolerance * in.user_into );
	}

	inline bool manual_steer( const input_t& in )
	{
		// Moving away or changing direction always belongs to the player.
		// When running at air speed, holding the same strafe cannot add
		// speed. Let prediction solve the inward press in that case.
		if ( !in.free_move )
			return false;
		if ( in.user_into < -1.f )
			return true;
		if ( side_request( in ) )
			return std::fabs( in.start.along ) < 200.f || in.user_along * in.start.along <= 0.f;
		return in.user_into <= 1.f;
	}

	// A ceiling clip cancels the rise before the second half of gravity.
	// A stop alone isn't a catch. It can only seed a verified second step.
	inline bool head_contact( float rising, float after, float half_gravity )
	{
		return rising > 3.f * half_gravity && std::fabs( after + half_gravity ) < .1f;
	}

	inline float press( const state_t& s, float target, bool duck, const input_t& in )
	{
		const float closing = ( s.gap - target ) / in.dt;
		const float dv = closing - s.closing;
		if ( dv == 0.f )
			return 0.f;
		const float wish = std::max( std::fabs( dv ) / in.accel, std::copysign( 1.f, dv ) * closing );
		return std::copysign( std::min( 450.f, wish / ( duck ? 0.34f : 1.f ) ), dv );
	}

	template < class Predict, class Preview >
	result_t search( const input_t& in, Predict predict, Preview preview, bool recheck_only = false )
	{
		const auto& s = in.start;
		const float margin = in.displacement ? in.ulp : std::max( 0.002f, 4.f * in.ulp );
		const bool catching = !in.jump && s.vz <= 150.f;
		// In Free Mode a slightly diagonal press used to test the two
		// raw stances and quit. Preserve that input on a miss, but still
		// check for a real landing when the wish points into the face.
		const bool manual = manual_steer( in );
		const bool tracking = in.user_along * s.along > 0.f && in.user_into >= 0.f && s.gap <= 2.f;
		const bool inward_pass = manual && ( tracking || ( in.user_into > 1.f && std::fabs( in.user_along ) <= .5f * in.user_into ) ) &&
		                         std::fabs( s.along ) >= 65.f && ( catching || ( in.jump && in.relaunch ) );
		const bool align = in.align && !in.jump && !side_request( in ) && std::fabs( s.along ) <= ( in.approach ? 165.f : 18.f );
		const float cap = in.approach ? std::max( 29.f, std::fabs( s.along ) ) : 16.f;
		float desired = align ? std::clamp( in.target_side / in.dt, -cap, cap ) : 0.f;
		if ( align && in.approach && std::fabs( s.along ) > 32.f && in.half_gravity > 0.f ) {
			// A moving approach cannot brake to zero in a single air tick.
			// Reach the saved horizontal coordinate on the descending tick.
			const float gravity = 2.f * in.half_gravity / in.dt;
			const float disc = s.vz * s.vz - 2.f * gravity * in.target_height;
			if ( disc >= 0.f ) {
				const float ticks = std::round( ( s.vz + std::sqrt( disc ) ) / ( 2.f * in.half_gravity ) );
				if ( ticks > 1.f )
					desired = std::clamp( in.target_side / ( ticks * in.dt ), -cap, cap );
			}
		}
		const int limit = catching ? 64 : ( in.jump ? 24 : 10 );
		result_t best;
		result_t capped_launch;
		move_t tried[ 64 ];
		int unique = 0;
		float best_cost = 0.f;
		bool done = false;
		bool clipped = false;
		move_t contact{};
		const auto test = [ & ]( move_t m, state_t* measured = nullptr, bool catch_only = false ) {
			if ( done )
				return;
			for ( int i = 0; i < unique; ++i )
				if ( tried[ i ].keys == m.keys && tried[ i ].duck == m.duck && tried[ i ].into == m.into && tried[ i ].side == m.side )
					return;
			state_t q{ };
			if ( best.probes >= limit || !predict( m, q ) ) {
				done = true;
				return;
			}
			tried[ unique++ ] = m;
			++best.probes;
			if ( !clipped && !in.jump && ( q.walk || q.pinned ) && !q.ground && q.duck == m.duck &&
			     q.gap >= -in.ulp && q.gap <= .08f && head_contact( s.vz, q.vz, in.half_gravity ) ) {
				contact = m;
				clipped = true;
			}
			if ( !q.walk || !std::isfinite( q.speed( ) ) || !std::isfinite( q.gap ) )
				return;
			if ( measured )
				*measured = q;
			if ( q.ground ) {
				if ( in.jump || !can_land( in, q ) )
					return;
				// Compare actual catches first. A full-speed miss used to
				// displace a valid catch after a small collision loss.
				if ( best.landed && ( q.z < best.end.z - 0.5f ||
				     ( q.z <= best.end.z + 0.5f && std::fabs( q.along ) <= std::fabs( best.end.along ) + 0.01f ) ) )
					return;
			} else {
				const bool launch_stance = in.jump && in.relaunch && m.duck == s.duck;
				if ( catch_only || ( inward_pass && !in.jump && !m.keys ) || best.landed || best.setup || ( m.duck != in.duck && !launch_stance ) ||
				     q.gap < -( launch_stance ? std::max( in.ulp, .0005f ) : in.ulp ) || ( in.jump && q.vz < in.min_launch ) )
					return;
				const float loss = std::max( 0.f, std::fabs( s.along ) - std::fabs( q.along ) );
				if ( !align && std::fabs( s.along ) > 2.f && q.along * s.along <= 0.f )
					return;
				if ( !align && in.jump && std::fabs( s.along ) >= 200.f && std::fabs( q.along ) < .99f * std::fabs( s.along ) ) {
					// The engine can cap an otherwise valid jump. Keep the
					// fastest launch in reserve until every release has run.
					if ( launch_stance && std::fabs( q.along ) > std::fabs( capped_launch.end.along ) )
						capped_launch = { m, q, true };
					return;
				}
				float cost = std::fabs( q.gap - margin ) + loss * in.dt + 0.25f * std::fabs( q.closing ) * in.dt;
				if ( align )
					cost = std::fabs( q.gap - in.target_gap ) + std::fabs( q.along - desired ) * in.dt;
				if ( !in.displacement && q.gap < margin * 0.5f )
					cost += 0.01f;
				if ( !align && m.keys && in.steer && q.gap <= std::max( s.gap, margin ) + in.ulp )
					cost -= 0.015f;
				if ( best.valid && cost >= best_cost )
					return;
				best_cost = cost;
			}
			best.move = m;
			best.end = q;
			best.valid = true;
			best.landed = q.ground;
			best.setup = false;
		};

		if ( manual && !( inward_pass && in.jump ) ) {
			test( { 0.f, in.duck, true }, nullptr, recheck_only );
			if ( catching && !best.landed )
				test( { 0.f, !in.duck, true }, nullptr, true );
			if ( !inward_pass || best.landed || recheck_only )
				return best;
		}
		if ( in.jump && in.relaunch ) {
			// A tiny release can still pin the standing hull on a displacement
			// edge when the previous crouch transition rounds differently.
			if ( in.displacement && std::fabs( s.along ) < 20.f ) {
				test( { -8.f, s.duck } );
				if ( best.valid )
					return best;
			}
			test( { launch_relief, s.duck } );
			if ( !best.valid )
				for ( float f : { -4.f, -8.f, -18.f, -32.f } ) {
					test( { f, s.duck } );
					if ( best.valid || done )
						break;
				}
			if ( best.valid )
				return best;
			if ( capped_launch.valid ) {
				capped_launch.probes = best.probes;
				return capped_launch;
			}
		}
		if ( in.planned && !in.jump )
			test( in.next, nullptr, true );
		if ( recheck_only || best.landed )
			return best.landed ? best : result_t{ };
		if ( catching && in.learned ) {
			test( *in.learned, nullptr, true );
			if ( best.landed )
				return best;
		}
		// A missed hint must not remove a normal search candidate (including
		// the coast measurement used for angled faces).
		unique = 0;
		if ( align ) {
			// Aim at the recorded hull origin, independent of which triangle
			// supplied the current trace. Only a predicted landing can win.
			const float dv = desired - s.along;
			// When speeding up, the wish must also reach the desired air speed.
			const float wish = std::max( std::fabs( dv ) / in.accel, std::copysign( 1.f, dv ) * desired );
			const float side = dv == 0.f ? 0.f : std::copysign( wish, dv );
			const auto toward = [ & ]( bool duck, float gap ) {
				test( { press( s, gap, duck, in ), duck, false, std::clamp( side / ( duck ? .34f : 1.f ), -450.f, 450.f ) } );
			};
			toward( in.duck, in.target_gap );
			if ( in.approach && !best.landed ) {
				// Follow the local face until the target plane is reachable.
				// Avoid entering a protruding triangle while moving sideways.
				toward( in.duck, .002f );
				if ( catching && std::fabs( in.target_side ) < .5f )
					toward( !in.duck, in.target_gap );
			}
			if ( best.landed )
				return best;
		}
		if ( !inward_pass || in.jump )
			test( { 0.f, in.duck, true } );
		state_t coast[ 2 ]{ };
		test( { 0.f, in.duck }, &coast[ 0 ] );
		if ( catching )
			test( { 0.f, !in.duck }, &coast[ 1 ] );

		// Measure vertical drift on angled faces and the actual change of
		// hull on duck/unduck. The alternate stance is only sent on a catch.
		const auto aim = [ & ]( int pass, float gap ) {
			const bool duck = pass ? !in.duck : in.duck;
			const auto& q = coast[ pass ];
			state_t base = s;
			if ( q.walk && !q.ground && q.duck == duck && std::fabs( q.closing - s.closing ) < 0.05f )
				base.gap = q.gap + s.closing * in.dt;
			test( { press( base, gap, duck, in ), duck } );
		};
		aim( 0, margin );
		// A stored wish only fits the original approach speed. Recompute
		// it from the live coast, including the measured stance change.
		if ( catching && in.learned && in.landing_gap >= -in.ulp && in.landing_gap <= .08f ) {
			aim( in.learned->duck != in.duck, std::max( 0.f, in.landing_gap ) );
			if ( best.landed )
				return best;
		}
		if ( in.jump ) {
			if ( !best.valid ) {
				test( { launch_relief, in.duck } );
				for ( int i = 1; i < 16 && !done && !best.valid; ++i )
					test( { -i / 16.f, in.duck } );
			}
			return best;
		}
		// Keep the first six probes useful even on a busy tick.
		if ( catching ) {
			aim( 0, 0.5f * in.ulp );
			aim( 1, 0.5f * in.ulp );
		}
		if ( best.landed )
			return best;
		// At a brush/displacement junction the nearest representable
		// position can pin the hull. Also try a small positive clearance.
		if ( catching && in.displacement && in.slope > .001f && s.gap <= .08f ) {
			aim( 0, .002f );
			aim( 1, .002f );
			if ( best.landed )
				return best;
		}

		// An angled brush rounds X and Y independently. Sample adjacent
		// positions along the face while keeping the same inward speed.
		// Only commit the small speed change on a measured landing.
		if ( catching && in.slope > .001f && std::fabs( s.along ) >= 65.f && s.gap <= .08f ) {
			const float dv = std::min( .4f, in.ulp / ( in.slope * in.dt ) );
			const bool running = !in.displacement && std::fabs( s.along ) >= 165.f;
			const auto trim = [ & ]( float speed, bool duck ) {
				const float side = -std::copysign( speed / in.accel, s.along );
				test( { press( s, .5f * in.ulp, duck, in ), duck, false, side / ( duck ? .34f : 1.f ) }, nullptr, true );
				return done || best.landed;
			};
			constexpr float phases[] = { .375f, .75f, .125f, .625f, .875f, .25f, .5f };
			for ( float fraction : phases )
				if ( trim( dv * fraction, in.duck ) || ( !running && trim( dv * fraction, !in.duck ) ) )
					return best;
			if ( running ) {
				// A gap in an angled seam can end one running step ahead.
				// Coast parallel to it, then use the measured next position.
				// Never replace the player's input for an unverified setup.
				if ( !s.duck && s.gap > 0.f && s.vz < -100.f && best.probes + 2 <= limit ) {
					const move_t coast_move{};
					state_t middle{}, end{};
					if ( !predict( coast_move, middle ) )
						return best;
					++best.probes;
					if ( middle.walk && !middle.ground && !middle.duck && middle.gap > 0.f && middle.gap <= .08f &&
					     middle.along * s.along > 0.f && std::fabs( middle.along ) >= .99f * std::fabs( s.along ) ) {
						const bool lift = -s.vz * in.dt > 4.5f;
						const move_t next{ press( middle, .5f * in.ulp, lift, in ), lift };
						if ( !preview( next, end ) )
							return best;
						++best.probes;
						if ( can_land( in, end ) ) {
							best.move = coast_move;
							best.end = middle;
							best.valid = best.setup = true;
							best.next = next;
							return best;
						}
					}
				}
				// Look beyond one rounding interval, still inside the live
				// one-percent limit checked against the actual landing.
				for ( float fraction : { .0096f, .0047f, .00735f, .00245f } )
					if ( trim( std::fabs( s.along ) * fraction, in.duck ) )
						return best;
				for ( float fraction : phases )
					if ( trim( dv * fraction, !in.duck ) )
						return best;
			}
		}

		if ( inward_pass )
			return best;

		// Displacement catches in the replay often moved the hull just
		// one or four float steps inward, even while rising. Aim relative
		// to the free trajectory so a change of triangle doesn't shift the
		// entire search by the trace epsilon. Try these before previews.
		const auto fine = [ & ]( float a, float b ) {
			if ( !in.displacement || s.gap > .06f )
				return;
			for ( float steps : { a, b } ) {
				for ( bool duck : { !in.duck, in.duck } )
					test( { press( s, s.gap - steps * in.ulp, duck, in ), duck }, nullptr, true );
				if ( done || best.landed )
					return;
			}
		};
		if ( catching && !clipped )
			fine( 1.f, 4.f );
		// Rising into the face can stop the ascent for a single tick.
		// Never send the deliberate press without a proven follow-up.
		if ( !best.landed && !clipped && s.vz > 3.f * in.half_gravity && s.gap <= .04f && std::fabs( s.along ) <= 2.f )
			test( { 30.f, in.duck }, nullptr, true );
		if ( done || best.landed || ( !catching && !clipped ) )
			return best;

		// Try a few two-tick catches before spending the budget on fine
		// presses. Re-run the first move for each independent second step.
		const auto setup = [ & ]( const move_t& a, const move_t* second = nullptr ) {
			for ( int i = 0; i < ( second ? 1 : 2 ); ++i ) {
				const bool duck = i ? !in.duck : in.duck;
				state_t q{ }, end{ };
				if ( best.probes + 2 > limit || !predict( a, q ) ) {
					done = true;
					break;
				}
				++best.probes;
				if ( ( !q.walk && !( q.pinned && head_contact( s.vz, q.vz, in.half_gravity ) ) ) ||
				     q.ground || q.duck != a.duck || q.gap < -in.ulp ||
				     ( std::fabs( s.along ) > 2.f && s.along * q.along <= 0.f ) )
					break;
				const move_t b = second ? *second : move_t{ press( q, 0.5f * in.ulp, duck, in ), duck };
				if ( !preview( b, end ) ) {
					done = true;
					break;
				}
				++best.probes;
				if ( can_land( in, end ) ) {
					best.move = a;
					best.end = q;
					best.valid = true;
					best.setup = true;
					best.next = b;
					break;
				}
			}
		};
		if ( clipped ) {
			const move_t release{ 0.f, !contact.duck };
			setup( contact, &release );
			if ( done || best.setup )
				return best;
			setup( contact );
			if ( done || best.setup || !catching )
				return best;
			fine( 1.f, 4.f );
			if ( done || best.landed )
				return best;
		}
		// Recreate the saved approach distance using this tick's velocity.
		// Only align if the next step from that position actually catches.
		if ( !done && in.learned && !in.learned->keys && in.learned_gap >= 0.f && in.learned_gap <= 2.f ) {
			setup( { press( s, in.learned_gap, in.duck, in ), in.duck }, in.learned );
			if ( !done && !best.setup && in.learned->duck != in.duck )
				setup( { press( s, in.learned_gap, in.learned->duck, in ), in.learned->duck }, in.learned );
			if ( best.setup )
				return best;
		}
		if ( !done && best.valid ) {
			const move_t first = best.move;
			setup( first );
		}
		// Reserve the first preview even with just twelve probes available.
		if ( !done && !best.setup && !best.landed && in.displacement && s.gap <= .08f ) {
			for ( float steps : { 4.f, 2.f, -1.f, 3.f, -2.f, 0.f, 6.f, 8.f } ) {
				aim( 0, steps * in.ulp );
				aim( 1, steps * in.ulp );
				if ( done || best.landed )
					return best;
			}
		}
		if ( !done && !best.setup )
			fine( 2.f, 8.f );
		for ( float gap : { 0.f, in.ulp, -in.ulp, 0.03125f } )
			for ( int pass : { 0, 1 } )
				aim( pass, gap );
		if ( best.landed || best.setup )
			return best;
		if ( !done && best.valid && in.displacement ) {
			// A crouch one tick earlier changes which part of the wall the
			// hull reaches. Only commit the flip on a verified second step.
			setup( { 0.f, !in.duck } );
			if ( best.setup )
				return best;
		}
		if ( !done && best.valid && s.vz <= 35.f ) {
			setup( { press( s, in.ulp, in.duck, in ), in.duck } );
			if ( !done && !best.setup )
				setup( { 0.f, in.duck } );
			if ( best.setup )
				return best;
		}

		const float unit = 0.03125f / ( in.accel * in.dt );
		const auto pair = [ & ]( float f ) {
			for ( bool duck : { in.duck, !in.duck } )
				test( { std::clamp( f * unit / ( duck ? 0.34f : 1.f ), -450.f, 450.f ), duck } );
		};
		for ( float f : { 0.1f, 0.4f, 1.f, 2.f, -0.1f, -0.4f } )
			pair( f );
		for ( float f = 0.0005f; f <= 0.05f && !done && !best.landed; f *= 1.4f )
			pair( f );
		return best;
	}
}
