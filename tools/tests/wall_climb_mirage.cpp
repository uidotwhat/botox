// Batch adapter for wall_climb_mirage.py. Every prediction comes from a
// dedicated-server bot. Replaying a prefix lets all bots advance together.
#include "../../csgo-sdk/hacks/movement/wall_climb_scan.h"
#include <iostream>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <string_view>

using namespace n_wall_climb::advanced;

int main( int argc, char** argv )
{
	std::cout << std::setprecision( 9 );
	std::ios::sync_with_stdio( false );
	std::cin.tie( nullptr );
	namespace scan = n_wall_climb::scan;
	const std::string_view mode = argc > 1 ? argv[ 1 ] : "";
	if ( mode == "--grid" || mode == "--standing" ) {
		scan::region_t region;
		scan::pos_t first{}, second{}, normal{};
		if ( !( std::cin >> first.x >> first.y >> first.z >> second.x >> second.y >> second.z >> normal.x >> normal.y >> normal.z ) )
			return 2;
		region.select( first, normal );
		region.select( second, normal );
		if ( !region.begin( ) )
			return 2;
		while ( region.busy ) {
			const int row = region.cursor % region.rows;
			const auto cell = region.next( );
			if ( mode == "--standing" || row % 2 == 0 ) {
				const auto target = mode == "--standing" ? region.standing_sample( cell ) : region.anchored( cell );
				std::cout << target.x << ' ' << target.y << ' ' << target.z << '\n';
			}
		}
		return 0;
	}
	if ( mode == "--samples" ) {
		for ( int disp : { 0, 1 } )
			for ( int phase = 0; phase < 4; ++phase )
				scan::airborne( 0, phase * 2, disp, [ & ]( bool duck, bool flip, float speed, float fall, bool stop = false ) {
					std::cout << disp << ' ' << phase << ' ' << duck << ' ' << flip << ' ' << speed << ' ' << fall << ' ' << stop << '\n';
					return false;
				} );
		return 0;
	}
	if ( mode == "--relief" ) {
		std::cout << launch_relief << '\n';
		return 0;
	}
	float nx, ny, nz, plane, air;
	int disp, budget, count;
	while ( std::cin >> nx >> ny >> nz >> plane >> air >> disp >> budget >> count ) {
		const float length = std::hypot( nx, ny );
		float vx, vy;
		const auto read = [ & ] {
			float x, y, z, vz;
			int flags, walk;
			if ( !( std::cin >> x >> y >> z >> vx >> vy >> vz >> flags >> walk ) )
				std::exit( 2 );
			const bool duck = ( flags & 2 ) != 0;
			const double gap = double( x ) * nx + double( y ) * ny + double( z ) * nz - plane -
			                   16. * ( std::fabs( double( nx ) ) + std::fabs( double( ny ) ) ) + std::min( 0., double( nz ) * ( duck ? 54 : 72 ) );
			return state_t{ float( gap / length ), -( vx * nx + vy * ny ) / length, ( vy * nx - vx * ny ) / length,
			                z, vz, duck, bool( flags & 1 ), walk == 1, x, y, walk == 2 };
		};
		const auto start = read( );
		const auto spacing = []( float p ) {
			return std::nextafter( std::fabs( p ), std::numeric_limits<float>::max( ) ) - std::fabs( p );
		};
		const float grid = std::max( { 1.9073486e-6f, spacing( start.x ) * std::fabs( nx / length ), spacing( start.y ) * std::fabs( ny / length ) } );
		const float friction = start.vz + 6.25f > 0 && start.vz + 6.25f <= 140 ? .25f : 1.f;
		if ( mode == "--finder" ) {
			const bool duck = budget != 0, flip = count != 0;
			const auto input = scan::approach_input( { start.x, start.y, start.z }, { vx, vy, start.vz },
				{ nx / length, ny / length, 0 }, { nx, ny, nz }, plane, duck ? 54.f : 72.f,
				scan::stance_lift( duck != flip, duck ), 1.f / 64, -6.25f, air * friction / 64 );
			const float gap = scan::sample_gap( grid, disp, start.along, duck, flip, false );
			std::cout << press( input.start, gap, duck, input ) << '\n';
			continue;
		}
		if ( mode == "--validate" ) {
			const auto land = read( );
			n_wall_climb::database::point_t p{ { start.x, start.y, start.z }, { land.x, land.y, land.z },
				{ nx, ny, nz }, { 0, bool( budget ) }, plane };
			std::cout << ( land.walk && land.ground && land.duck == bool( budget ) &&
			               scan::valid_contact( p, count != 0, ( start.vz - 6.25f ) / 64 ) &&
			               ( !start.along || start.along * land.along > 0 ) ) << '\n';
			continue;
		}
		input_t in{ start, 1.f / 64, air * friction / 64, grid, -std::numeric_limits<float>::max( ), start.duck, bool( disp ), start.ground };
		in.slope = std::min( std::fabs( nx ), std::fabs( ny ) ) / length;
		in.relaunch = start.ground;
		if ( mode == "--oblique" ) {
			in.free_move = in.steer = true;
			in.user_into = 420.f;
			in.user_along = 160.f;
		}
		if ( mode == "--steer" || mode == "--align-steer" || mode == "--mid" ) {
			in.free_move = true;
			in.user_into = 450.f;
		}
		if ( ( mode == "--align" || mode == "--align-steer" ) && !start.ground ) {
			float tx, ty;
			if ( !( std::cin >> tx >> ty ) )
				return 2;
			in.align = true;
			in.target_side = ( nx * ( ty - start.y ) - ny * ( tx - start.x ) ) / length;
			in.target_gap = start.gap + ( nx * ( tx - start.x ) + ny * ( ty - start.y ) ) / length;
			in.approach = std::fabs( in.target_side ) > 2.f || std::fabs( start.along ) > 18.f || in.slope > .001f;
		}
		if ( mode == "--mid" && !start.ground ) {
			static n_wall_climb::database::store_t db;
			db.select( "build/mirage-lab/test-inputs", "de_mirage" );
			const scan::pos_t pos{ start.x, start.y, start.z };
			if ( auto* p = db.vertical_target( pos, { nx, ny, nz }, -48.f, start.vz, 800.f, start.along ) ) {
				const auto d = p->land - pos;
				in.align = in.approach = true;
				in.target_height = d.z;
				in.target_side = ( nx * d.y - ny * d.x ) / length;
				in.target_gap = start.gap + ( nx * d.x + ny * d.y ) / length;
			}
		}
		if ( mode == "--free" ) {
			const state_t keys[] = { read( ), read( ) };
			in.free_move = true;
			in.planned = true;
			in.next = { 30.f, false };
			in.learned = &in.next;
			bool preserved = true;
			const auto r = search( in, [ & ]( move_t m, state_t& q ) {
				preserved &= m.keys && m.into == 0.f;
				q = keys[ m.duck ];
				return true;
			}, []( move_t, state_t& ) { return false; } );
			if ( !preserved || ( r.valid && !r.move.keys ) )
				return 4;
			std::cout << ( r.valid && r.move.duck ) << '\n';
			continue;
		}
		int index = 0;
		move_t first{}, second{};
		bool need = false, chain = false;
		const auto probe = [ & ]( move_t m, state_t& q, bool next ) {
			if ( index >= budget || need )
				return false;
			if ( !next )
				first = m;
			if ( index == count ) {
				need = true;
				chain = next;
				second = m;
				return false;
			}
			++index;
			q = read( );
			return true;
		};
		const auto result = search( in, [ & ]( auto m, auto& q ) { return probe( m, q, false ); },
		                           [ & ]( auto m, auto& q ) { return probe( m, q, true ); } );
		if ( index != count )
			return 3;
		if ( !need ) {
			first = result.move;
			second = result.next;
			chain = result.setup;
		}
		const auto fwd = [ & ]( move_t m ) { return m.keys ? in.user_into : m.into; };
		const auto side = [ & ]( move_t m ) { return m.keys ? in.user_along : m.side; };
		std::cout << ( need ? "probe" : result.landed || result.setup ? "verify" : !result.valid ? "miss" : start.ground ? "launch" : "advance" )
		          << ' ' << fwd( first ) << ' ' << first.duck << ' ' << chain << ' ' << fwd( second ) << ' ' << second.duck
		          << ' ' << side( first ) << ' ' << side( second ) << '\n';
	}
}
