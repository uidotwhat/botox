#include "../../csgo-sdk/hacks/movement/edge_surf_core.h"
#include <cassert>
#include <cstdio>
#include <string_view>
using namespace n_es;
// Standalone C++20 regression test. Start at the end of a standing pin on
// an infinite brush ledge. Model air acceleration, a crouch lift and float
// rounding across a split top sweep. No engine or game assets required.
struct World {
	float dt, pin, k_acc, max_speed = 250;
	float duck_speed = 8, now = 1, last_duck = 0, duck_gap = .4f;
	bool debug = false;
	int budget = 192, count = 0;
	st_t begin{ }, cur{ }, saved{ };
	edge_t edge{ };
	int sims_left( ) const
	{
		return budget - count;
	}
	int used( ) const
	{
		return count;
	}
	hull_t hull( bool duck ) const
	{
		return { mk( -16, -16, 0 ), mk( 16, 16, duck ? 54 : 72 ) };
	}
	void reset( )
	{
		cur = begin;
	}
	st_t start( )
	{
		reset( );
		return cur;
	}
	bool save( int )
	{
		saved = cur;
		return true;
	}
	void load( int )
	{
		cur = saved;
	}
	void note( char, const char* ) { }
	void trace( v3 a, v3 b, v3 lo, v3 hi, hit_t& hit )
	{
		hit     = { };
		auto g0 = gap( edge, a, { lo, hi } ), g1 = gap( edge, b, { lo, hi } );
		if ( a.z == b.z && a.z + lo.z < edge.top && g0 >= 0 && g1 < 0 ) {
			hit.n    = edge.n;
			hit.d    = edge.d;
			hit.frac = g0 / ( g0 - g1 );
		} else if ( a.z > edge.top && b.z <= edge.top && g0 <= 0 ) {
			hit.n    = mk( 0, 0, 1 );
			hit.d    = edge.top;
			hit.frac = ( a.z - edge.top ) / ( a.z - b.z );
		}
		hit.end = mk( a.x + ( b.x - a.x ) * hit.frac, a.y + ( b.y - a.y ) * hit.frac, a.z + ( b.z - a.z ) * hit.frac );
	}
	st_t sim( mv_t m )
	{
		assert( count < budget );
		count++;
		auto& v = cur.v;
		auto& o = cur.o;
		if ( m.duck != cur.duck )
			o.z += m.duck ? 9.f : -9.f;
		cur.duck  = m.duck;
		auto h    = hull( m.duck );
		float yaw = m.yaw / k_rad, dx = cosf( yaw ), dy = sinf( yaw );
		float wish   = std::min( max_speed, m.wish * ( m.duck ? k_duck_crop : 1.f ) );
		float change = std::clamp( std::min( 30.f, wish ) - dx * v.x - dy * v.y, 0.f, wish * k_acc );
		v.x += dx * change;
		v.y += dy * change;
		v3 p = o;
		o.x += v.x * dt;
		o.y += v.y * dt;
		o.z += ( v.z + pin ) * dt;
		v.z += 2 * pin;
		if ( p.z > edge.top && o.z <= edge.top && gap( edge, o, h ) <= 0 ) {
			float t = ( p.z - edge.top - k_eps ) / ( p.z - o.z );
			if ( t >= k_min_frac && t < 1.f ) {
				o.x = ( p.x + v.x * dt * t ) + v.x * ( dt - dt * t );
				o.y = ( p.y + v.y * dt * t ) + v.y * ( dt - dt * t );
				o.z = edge.top + k_eps;
				v.z = pin;
			}
		}
		cur.ground = ( gap( edge, o, h ) <= 0 && o.z >= edge.top && o.z <= edge.top + 2 );
		if ( cur.ground )
			v.z = 0;
		return cur;
	}
};
struct Results {
	int cases = 0, lift = 0, second = 0, ground = 0;
	double gain = 0;
	void run( int budget, bool advanced, bool strafe, int rate, float angle, float speed, float d, float side, float cl )
	{
		World w;
		w.dt         = 1.f / rate;
		w.pin        = -400 * w.dt;
		w.k_acc      = 12 * w.dt;
		w.budget     = budget;
		w.edge.brush = true;
		w.edge.n     = mk( cosf( angle / k_rad ), sinf( angle / k_rad ), 0 );
		w.edge.d     = d;
		auto n       = w.edge.n;
		float r      = d + 16 * ( fabsf( n.x ) + fabsf( n.y ) ) + .00025f;
		w.begin.o    = mk( r * n.x - side * n.y, r * n.y + side * n.x, k_eps );
		w.begin.v    = mk( -speed * n.y - cl * n.x, speed * n.x - cl * n.y, w.pin );
		w.begin.walk = true;
		mem_t m;
		m.cmd = 0;
		m.own = m.sent_pin = true;
		m.face             = w.edge;
		in_t in;
		in.advanced   = advanced;
		in.stance     = true;
		in.autostrafe = strafe;
		// Hold forward along the edge in half the cases.
		in.keys = speed > 0;
		in.user = { atan2f( w.begin.v.y, w.begin.v.x ) * k_rad, 450, false };
		++cases;
		for ( int j = 1; j <= 24; j++ ) {
			w.count    = 0;
			out_t move = tick( w, m, j, in );
			if ( !move.own )
				break;
			w.reset( );
			w.count = 0;
			w.begin = w.sim( move.mv );
			if ( w.begin.ground ) {
				ground++;
				break;
			}
			if ( move.act == 'U' )
				lift++;
			if ( move.pin ) {
				assert( verdict( w, w.edge, w.hull( w.begin.duck ), w.begin, fabsf( speed ) ) == k_pin );
				second++;
				gain += fabsf( along( w.edge, w.begin.v ) ) - fabsf( speed );
				break;
			}
			if ( w.begin.o.z < 0 )
				break;
		}
	}
};
bool check( int budget, bool advanced, bool strafe )
{
	Results results;
	for ( int rate : { 64, 128 } )
		for ( float angle : { 0.f, 22.5f, 45.f, 90.f, 135.f, 180.f } )
			for ( float speed : { -400.f, -250.f, 250.f, 400.f } )
				for ( float d : { -1024.f, 256.f, 1200.f, 2048.f } )
					for ( float side : { 0.f, 233.f, 1754.f } )
						for ( float cl : { -12.f, 0.f, 3.f } )
							results.run( budget, advanced, strafe, rate, angle, speed, d, side, cl );
	const auto& [ cases, lift, second, ground, gain ] = results;
	printf( "budget %d adv %d strafe %d / %d cases: lift %d second %d grounded %d gain %.2f\n", budget, advanced, strafe, cases, lift, second, ground,
	        gain / std::max( second, 1 ) );
	// The reduced budget can miss a diagonal rounding window. Require
	// at least 95% repeats there and every repeat with the full budget.
	return !ground && second * 100 >= cases * ( budget == 192 ? 100 : 95 ) && ( !strafe || gain >= 8. * second );
}
// The lab supplies the actual start of every tick. Only the candidate search
// uses the single-brush model. The next state comes from the game server.
int mirage_driver( )
{
	World w;
	mem_t memory;
	w.edge.brush = true;
	w.edge.n = mk( -1.f, 0.f, 0.f );
	w.edge.d = -760.f;
	w.edge.top = -109.f;
	auto& s = w.begin;
	int rate, cmd, mode;
	float yaw;
	while ( scanf( "%d%d%d%f%f%f%f%f%f%f", &rate, &cmd, &mode, &yaw, &s.o.x, &s.o.y, &s.o.z, &s.v.x, &s.v.y, &s.v.z ) == 10 ) {
		if ( cmd == 1 )
			memory = { };
		w.count = 0;
		w.dt = 1.f / rate;
		w.pin = -400.f * w.dt;
		w.k_acc = 12.f * w.dt;
		s.walk = true;
		in_t in;
		in.advanced = mode != 0;
		in.ebanat = mode == 1 || mode == 3;
		in.avoid_loss = mode != 1;
		in.jump_exit = mode == 3;
		in.autostrafe = in.keys = true;
		in.stance = false;
		in.user = { yaw, 450.f, false };
		in.wx = 450.f * cosf( yaw / k_rad );
		in.wy = 450.f * sinf( yaw / k_rad );
		const auto result = tick( w, memory, cmd, in );
		const auto move = result.own ? result.mv : in.user;
		printf( "%c %.9g %.9g\n", result.act, move.wish, move.yaw );
		fflush( stdout );
	}
	return 0;
}

int main( int argc, char** argv )
{
	if ( argc == 2 && std::string_view( argv[ 1 ] ) == "--mirage" )
		return mirage_driver( );
	bool pass = true;
	for ( int budget : { 16, 192 } )
		for ( bool advanced : { false, true } )
			for ( bool strafe : { false, true } )
				pass &= check( budget, advanced, strafe );
	return pass ? 0 : 1;
}
