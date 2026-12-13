#include "../../csgo-sdk/hacks/movement/wall_climb_advanced.h"
#include <cstdio>

using namespace n_wall_climb::advanced;

// Standalone C++20 model of an angled wall and a narrow strip at z=28.
// Resolve the motion into its normal and tangent to detect lateral pushes.
struct wall_t {
	float dt, slope, width;
	bool duck_only;
	state_t step( state_t q, move_t m ) const
	{
		const float lift = m.duck == q.duck ? 0.f : ( m.duck ? 9.f : -9.f );
		q.z += lift;
		q.duck            = m.duck;
		const float old_z = q.z;
		const float wish  = std::min( 250.f, std::fabs( m.into ) * ( q.duck ? .34f : 1.f ) );
		const float sign  = m.into < 0 ? -1.f : 1.f;
		q.closing += sign * std::clamp( std::min( 30.f, wish ) - q.closing * sign, 0.f, wish * 12.f * dt );
		const float dz = ( q.vz - 400.f * dt ) * dt;
		q.gap += slope * ( dz + lift ) - q.closing * dt;
		if ( q.gap < 0 ) {
			q.gap     = 0;
			q.closing = 0;
		}
		q.z += dz;
		q.vz -= 800.f * dt;
		if ( q.vz < 0 && q.z <= 30 && old_z >= 28 && q.gap <= width && ( !duck_only || q.duck ) ) {
			q.z      = 28;
			q.ground = true;
			q.vz     = 0;
		}
		return q;
	}
};

bool sweep( int budget )
{
	int total = 0, landed = 0, drift = 0, peak = 0, planned = 0;
	for ( int rate : { 64, 128 } )
		for ( float slope : { 0.f, .001f, -.001f } )
			for ( float along : { 0.f, 250.f, -250.f, 400.f, -400.f } )
				for ( float closing : { 0.f, 40.f, 250.f } )
					for ( float width : { .0001f, .001f, .01f } )
						for ( bool duck_only : { false, true } )
							for ( float start : { .01f, .03125f, 1.f, 4.f } ) {
								if ( closing == 0 && start > .08f )
									continue;
								++total;
								float dt = 1.f / rate;
								wall_t wall{ dt, slope, width, duck_only };
								input_t in = {
									{ start, closing, along, 0, 290, false, false, true }, dt, 12 * dt, .000061035f, -10, false, false, false
								};
								for ( int tick = 0; tick < rate && in.start.z >= 0; ++tick ) {
									if ( !near_face( in.start.gap, in.start.closing, dt ) ) {
										in.start = wall.step( in.start, { 0, false } );
										continue;
									}
									int left = budget;
									state_t first{ };
									const auto run = [ & ]( move_t m, state_t& q ) {
										if ( left-- <= 0 )
											return false;
										q = first = wall.step( in.start, m );
										return true;
									};
									const auto preview = [ & ]( move_t m, state_t& q ) {
										if ( left-- <= 0 )
											return false;
										q = wall.step( first, m );
										return true;
									};
									const auto r = search( in, run, preview );
									if ( !r.valid )
										break;
									peak = std::max( peak, r.probes );
									if ( r.end.along != along ) {
										++drift;
										break;
									}
									in.start   = r.end;
									in.planned = r.setup;
									in.next    = r.next;
									if ( r.setup )
										++planned;
									if ( r.landed ) {
										++landed;
										break;
									}
								}
							}
	std::printf( "budget %d, landed %d/%d, lateral changes %d, planned %d, peak %d\n", budget, landed, total, drift, planned, peak );
	return landed == total && !drift && planned > 0 && peak <= budget;
}

bool guards( )
{
	if ( near_face( 1, 0, 1.f / 64 ) || !near_face( 5, 250, 1.f / 64 ) )
		return false;
	input_t in = { { .002f, 0, 350, 28, -15, false, false, true }, 1.f / 64, 12.f / 64, .00006f, 20, false, false, false };
	auto none  = []( move_t, state_t& ) { return false; };
	int count  = 0;
	// An airborne miss with slightly more speed must never replace a catch.
	auto pick = search(
		in,
		[ & ]( move_t, state_t& q ) {
			q = in.start;
			++count;
			q.ground = count != 1;
			if ( count == 2 )
				q.along = 0;
			if ( count == 3 )
				q.z = 0;
			if ( count == 4 )
				q.along = 340;
			return count <= 4;
		},
		none );
	if ( !pick.landed || pick.end.along != 340 || pick.probes != 4 )
		return false;
	if ( search( in, none, none ).valid )
		return false;
	// Revalidate a planned duck against the actual next tick. If it missed,
	// a later successful standing catch should win instead.
	in.planned     = true;
	in.next        = { .1f, true };
	auto corrected = search(
		in,
		[ & ]( move_t m, state_t& q ) {
			q        = in.start;
			q.ground = !m.duck;
			return true;
		},
		none );
	if ( !corrected.landed || corrected.move.duck )
		return false;
	// If the wall disappears below the hull, only the previously
	// predicted catch can still claim the input, and only after a recheck.
	for ( bool lands : { false, true } ) {
		int probes = 0;
		const auto saved = search( in, [ & ]( move_t m, state_t& q ) {
			++probes;
			q = in.start;
			q.ground = lands && m.duck && m.into == in.next.into;
			return true;
		}, none, true );
		if ( probes != 1 || saved.valid != lands || saved.landed != lands )
			return false;
	}
	in.start.ground = in.jump = true;
	in.min_launch             = 225;
	auto launch               = search(
        in,
        [ & ]( move_t m, state_t& q ) {
            q        = in.start;
            q.ground = false;
            q.vz     = m.into == -.5f ? 280.f : 25.f;
            return true;
        },
        none );
	return launch.valid && launch.end.vz == 280.f;
}

int main( )
{
	bool ok = guards( );
	ok &= sweep( 12 );
	ok &= sweep( 64 );
	return ok ? 0 : 1;
}
