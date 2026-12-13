#include "../../csgo-sdk/hacks/movement/wall_climb_advanced.h"
// Standalone C++20 test. Infinite straight wall, narrow landing strip,
// local normal/tangent coordinates, gravity 800 and a fixed air cap.
#include <cstdio>
using namespace n_wall_climb::advanced;
state_t simulate( const input_t& in, move_t move, float width, bool duck_only )
{
	auto q = in.start;
	if ( move.keys )
		move = { 450, 0, in.duck };
	if ( move.duck != q.duck )
		q.z += move.duck ? 9 : -9;
	const float old_z = q.z;
	q.duck    = move.duck;
	float len = std::hypot( move.into, move.along );
	if ( len > 0 ) {
		float nx = move.into / len, ny = move.along / len;
		float wish = std::min( in.max_speed, len * ( q.duck ? .34f : 1.f ) );
		float add  = std::clamp( std::min( 30.f, wish ) - q.closing * nx - q.along * ny, 0.f, wish * in.accel );
		q.closing += add * nx;
		q.along += add * ny;
	}
	q.gap -= q.closing * in.dt;
	if ( q.gap < 0 ) {
		q.gap     = 0;
		q.closing = 0;
	}
	q.z += ( q.vz - 400 * in.dt ) * in.dt;
	q.vz -= 800 * in.dt;
	if ( q.vz < 0 && q.z <= 30 && old_z >= 28 && q.gap <= width && ( !duck_only || q.duck ) ) {
		q.ground = true;
		q.z      = 28;
		q.vz     = 0;
	}
	return q;
}
struct stats_t {
	int budget;
	int cases = 0, landed = 0, kept = 0, room = 0, retained = 0, peak = 0;

	void run( int rate, float speed, float angle, float width, float gap, bool duck_only )
	{
		const float a = angle * .0174532925f, dt = 1.f / rate;
		input_t in = { { gap, speed * std::sin( a ), speed * std::cos( a ), 0, 290, false, false, true },
			           dt,
			           12 * dt,
			           250,
			           .000061035f,
			           -10,
			           false,
			           false,
			           false,
			           speed };
		if ( gap > 2 && gap > in.start.closing * .45f )
			return;
		cases++;
		const bool enough = runout( in.start.closing, in.start.along, std::min( 30.f, in.accel * 250 ), dt ) < gap;
		room += enough;
		for ( int k = 0; k < rate && in.start.z >= 0; k++ ) {
			if ( !approach_due( in ) ) {
				in.start = simulate( in, { 0, 0, false }, width, duck_only );
				continue;
			}
			int left = budget;
			const result_t r = search( in, [ & ]( move_t m, state_t& q ) {
				if ( left-- <= 0 )
					return false;
				q = simulate( in, m, width, duck_only );
				return true;
			} );
			if ( !r.valid )
				return;
			peak     = std::max( peak, r.probes );
			in.start = r.end;
			if ( r.landed ) {
				landed++;
				bool preserved = r.end.speed( ) >= speed - .05f;
				kept += preserved;
				retained += enough && preserved;
				return;
			}
		}
	}
};

bool sweep( bool duck_only, int budget )
{
	stats_t stats{ budget };
	for ( float speed : { 180.f, 250.f, 320.f, 400.f, 500.f } )
		for ( int rate : { 64, 128 } )
			for ( float angle : { 0.f, 10.f, 30.f, 45.f, 60.f, 90.f } )
				for ( float width : { .0001f, .001f, .01f } )
					for ( float gap : { .025f, 1.f, 4.f, 12.f, 24.f, 48.f, 70.f, 96.f, 128.f, 160.f, 192.f } )
						stats.run( rate, speed, angle, width, gap, duck_only );
	std::printf( "duck only %d, landed %d/%d, retained %d, with room %d/%d, peak probes %d\n", duck_only, stats.landed, stats.cases, stats.kept,
	             stats.retained, stats.room, stats.peak );
	return stats.landed == stats.cases && stats.retained == stats.room && stats.kept > stats.room && stats.peak <= budget;
}

bool guards( )
{
	input_t in = { { .002f, 0, 350, 28, -15, false, false, true }, 1.f / 64, 12.f / 64, 250, .00006f, 20, false, false, false };
	// A slower first hit, a seam stop, and a lower floor must not displace
	// the only fast catch, even when the budget expires immediately after it.
	int count = 0;
	auto pick = search( in, [ & ]( move_t m, state_t& q ) {
		q        = in.start;
		q.ground = true;
		++count;
		if ( count == 1 )
			q.along = 190;
		if ( count == 2 )
			q.along = 0;
		if ( count == 3 )
			q.z = 0;
		if ( count == 4 )
			q.along = 351;
		return count <= 4;
	} );
	if ( !pick.landed || pick.end.along != 351 || pick.probes != 4 )
		return false;
	auto empty = search( in, []( move_t, state_t& ) { return false; } );
	if ( empty.valid )
		return false;
	in.start.ground = in.jump = true;
	in.min_launch             = 225;
	auto launch               = search( in, [ & ]( move_t m, state_t& q ) {
        q        = in.start;
        q.ground = false;
        q.vz     = m.into == -.5f ? 280.f : 25.f;
        return true;
    } );
	return launch.valid && launch.end.vz == 280.f;
}
int main( )
{
	bool ok = guards( );
	for ( int budget : { 12, 64 } ) {
		ok &= sweep( false, budget );
		ok &= sweep( true, budget );
	}
	return ok ? 0 : 1;
}
