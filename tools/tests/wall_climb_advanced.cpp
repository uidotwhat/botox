#include "../../csgo-sdk/hacks/movement/wall_climb_advanced.h"
#include "../../csgo-sdk/hacks/movement/wall_climb_database.h"
#include "../../csgo-sdk/hacks/movement/wall_climb_scan.h"
#include <chrono>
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
								if ( closing == 0 && start > 2.f )
									continue;
								++total;
								float dt = 1.f / rate;
								wall_t wall{ dt, slope, width, duck_only };
								input_t in = {
									{ start, closing, along, 0, 290, false, false, true }, dt, 12 * dt, .000061035f, -10, false, false, false
								};
								for ( int tick = 0; tick < rate && in.start.z >= 0; ++tick ) {
									if ( !near_face( in.start.gap, in.start.closing, dt, true ) ) {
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
	if ( near_face( 1, 0, 1.f / 64 ) || !near_face( 5, 250, 1.f / 64 ) || !near_face( 2, 0, 1.f / 64, true ) || near_face( 3, 0, 1.f / 64, true ) )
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
		int probes       = 0;
		const auto saved = search(
			in,
			[ & ]( move_t m, state_t& q ) {
				++probes;
				q        = in.start;
				q.ground = lands && m.duck && m.into == in.next.into;
				return true;
			},
			none, true );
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

bool regions( )
{
	using namespace n_wall_climb::database;
	using namespace n_wall_climb::scan;
	const pos_t origin{ 8, 24, 16 };
	for ( pos_t normal : { pos_t{ 1, 0, 0 }, pos_t{ 0, -1, 0 }, pos_t{ .6f, .8f, 0 }, pos_t{ .96f, 0, -.28f } } ) {
		for ( float sign : { 1.f, -1.f } ) {
			region_t box;
			if ( box.begin( ) || !box.select( origin, normal ) || box.begin( ) || box.corners != 1 )
				return false;
			const auto other = origin + box.along * ( sign * 11.f ) + box.up * ( -sign * 6.5f );
			if ( !box.select( other, normal * -1.f ) || !box.begin( ) || box.total( ) != 56 || box.contains( other + normal * 8.f ) ||
			     box.contains( box.at( 1.5f, .5f ) ) )
				return false;
			pos_t last{ };
			int visits = 0;
			while ( box.busy ) {
				last = box.next( );
				if ( !box.contains( last ) || ++visits > box.total( ) || std::fabs( ( last - origin ).dot( normal ) ) > .0001f )
					return false;
				point_t p{ last, last + pos_t{ normal.x, normal.y, 0 } * 20.f, normal, { }, origin.dot( normal ) };
				if ( !p.valid( ) || p.marker( ).dist_sq( last ) > .00001f || p.marker( ).z != last.z )
					return false;
			}
			if ( visits != box.total( ) || last.dist_sq( box.at( 1.f, box.height > 0 ? 0.f : 1.f ) ) > .00001f || !box.begin( ) || box.cursor ||
			     !box.select( origin, normal ) || box.busy || box.corners != 1 )
				return false;
			if ( !box.select( origin, normal ) || !box.begin( ) || box.total( ) < 4 )
				return false;
			box = { };
			if ( box.corners || box.busy || box.begin( ) )
				return false;
		}
	}
	return true;
}

// Count collision queries, not wall-clock time. Compare every short sweep
// with an exhaustive scan of the same narrow ledges and an empty wall.
bool scan_cost( bool empty )
{
	using namespace n_wall_climb::scan;
	region_t box;
	const pos_t normal{ -1, 0, 0 };
	if ( !box.select( { -1440, -2048, -200 }, normal ) || !box.select( { -1440, -1792, -72 }, normal ) || !box.begin( ) )
		return false;
	int direct = 0, fast = 0, hits = 0;
	while ( box.busy ) {
		auto at = box.next( );
		at.z += .95f;
		++direct; // local face
		++fast;
		for ( int duck = 0; duck < 2; ++duck ) {
			for ( size_t i = 0; i < region_t::offset_count; ++i ) {
				const auto sweep = [ & ]( float depth ) {
					float stop = at.z - depth;
					if ( !empty ) {
						for ( float z : { -72.f, -81.05f, -106.27f, -133.21f, -163.309f, -199.8f } ) {
							// Include a partially obstructed column and offset-specific lips.
							if ( z > -90.f && ( !duck || at.y < -2000.f ) )
								continue;
							if ( z < -125.f && i != 1 && i != 3 )
								continue;
							if ( z <= at.z && z > stop )
								stop = z;
						}
					}
					return stop;
				};
				++direct;
				const bool expected = sweep( 2.f ) > at.z - 2.f;
				const bool probe    = box.lanes[ duck ][ i ].needs_probe( at, -199.05f, [ & ]( float depth ) {
                    ++fast;
                    return sweep( depth );
                } );
				fast += probe;
				if ( expected && !probe )
					return false;
				hits += expected;
			}
		}
	}
	std::printf( "%s: %d -> %d face and hull traces, %d candidate hits preserved\n", empty ? "empty wall" : "ledges", direct, fast, hits );
	return fast < direct / 3 && ( empty || hits > 0 );
}

bool scan_guards( )
{
	using namespace n_wall_climb::scan;
	lane_t lane;
	const auto clear = []( float depth ) { return 100.f - depth; };
	if ( lane.needs_probe( { 1, 0, 100 }, 0, clear ) )
		return false;
	const auto blocked = []( float ) { return 99.f; };
	// A one-ULP shift can change the support. Never reuse the previous miss.
	if ( !lane.needs_probe( { std::nextafter( 1.f, 2.f ), 0, 99 }, 0, blocked ) )
		return false;
	lane = { };
	if ( lane.needs_probe( { 1, 0, 100 }, 0, []( float ) { return 90.f; } ) )
		return false;
	// Exact checks resume just above the first obstruction.
	return lane.needs_probe( { 1, 0, 92.1f }, 0, []( float ) { return 90.f; } );
}

bool learning( const std::filesystem::path& dir )
{
	using namespace n_wall_climb::database;
	store_t db;
	const point_t p{ { 10, 4, 29 }, { 10, 5, 28 }, { 1, 0, 0 }, { .001234567f, true } };
	pending_t pending{ 42, p };
	if ( pending.confirmed( 42, true, p.land ) || pending.confirmed( 43, false, p.land ) || pending.confirmed( 44, true, p.land ) ||
	     pending.confirmed( 43, true, { 10, 5, 0 } ) || !pending.confirmed( 43, true, p.land ) )
		return false;
	if ( !db.select( dir, "de_mirage" ) || !db.remember( p ) || !db.save( ) )
		return false;
	auto near = p;
	near.land.y += .25f;
	db.remember( near );
	if ( db.entries( ).size( ) != 1 )
		return false;
	auto corner   = p;
	corner.normal = { 0, -1, 0 };
	db.remember( corner );
	auto high  = p;
	high.plane = -6.25f;
	high.land.z += 8.f;
	high.start.z += 8.f;
	db.remember( high );
	if ( db.entries( ).size( ) != 3 || !db.save( ) || !db.select( dir, "workshop/22/other" ) || !db.entries( ).empty( ) )
		return false;
	std::ofstream( dir / "wallclimb/wc_de_mirage.txt", std::ios::app ) << "invalid\n10 4 29 10 5 28 1 0 0 451 0 0\n";
	store_t reload;
	reload.select( dir, "de_mirage" );
	const auto* hit  = reload.nearest( p.start, &p.normal );
	const auto* turn = reload.nearest( p.start, &corner.normal );
	const auto* up   = reload.nearest( high.start, &p.normal );
	if ( !up || !hit || up->marker( ).x != -6.25f || hit->marker( ).x != -6.f || reload.remember( p, false ) )
		return false;
	if ( reload.entries( ).size( ) != 3 || !hit || !turn || !up || hit->move.into != p.move.into || !hit->move.duck || turn->normal.y != -1 ||
	     up->land.z != high.land.z || reload.nearest( { 100, 100, 100 }, &p.normal ) )
		return false;
	input_t in = { { .002f, 0, 230, 29, -15, false, false, true }, 1.f / 64, 12.f / 64, .00006f, 20, false, false, false };
	in.learned = &hit->move;
	auto none  = []( move_t, state_t& ) { return false; };
	for ( bool exact : { true, false } ) {
		auto r = search(
			in,
			[ & ]( move_t m, state_t& q ) {
				q        = in.start;
				q.ground = exact ? m.duck && m.into == p.move.into : m.keys;
				return true;
			},
			none );
		if ( !r.landed || ( exact ? r.probes != 1 : !r.move.keys ) )
			return false;
		std::printf( "%s: %d probes\n", exact ? "saved catch" : "stale catch fallback", r.probes );
	}
	// A repeat approach reaches the recorded offset one tick later. The
	// move may only be sent if the preview succeeds from the new offset.
	in.learned_gap     = .0013f;
	in.start.gap       = .03125f;
	const float target = press( in.start, in.learned_gap, false, in );
	float first        = 0.f;
	for ( bool reaches : { true, false } ) {
		auto r = search(
			in,
			[ & ]( move_t m, state_t& q ) {
				q     = in.start;
				first = m.into;
				return true;
			},
			[ & ]( move_t m, state_t& q ) {
				q        = in.start;
				q.ground = reaches && first == target && m.duck && m.into == p.move.into;
				return true;
			} );
		if ( r.setup != reaches || ( reaches && ( r.move.into != target || r.next.into != p.move.into || r.probes > 10 ) ) )
			return false;
	}
	if ( !db.remember( p ) || !db.save( ) || !reload.clear( false ) || !reload.entries( ).empty( ) )
		return false;
	store_t fresh;
	fresh.select( dir, "de_mirage" );
	if ( !fresh.entries( ).empty( ) || !fresh.select( dir, "workshop/22/other" ) || fresh.entries( ).size( ) != 1 || !fresh.clear( true ) ||
	     !fresh.entries( ).empty( ) || std::filesystem::exists( dir / "wallclimb" ) )
		return false;
	return fresh.remember( p ) && fresh.save( );
}

bool moving_contacts( const std::filesystem::path& dir )
{
	using namespace n_wall_climb::database;
	using namespace n_wall_climb::scan;
	const pos_t n{ 1, 0, 0 };
	const point_t mid{ { 16.002f, 0, 10 }, { 16.00004f, 3.5f, 16.59f }, n, { 1.97f, true }, 0.f, source_t::live };
	if ( !valid_contact( mid, true ) || valid_contact( mid, false ) )
		return false;
	point_t stale{ mid.land, mid.land, n, { 0, true }, 0.f };
	if ( stale.usable( ) || valid_contact( stale, false ) )
		return false;
	store_t db;
	db.select( dir, "moving" );
	if ( !db.remember( stale ) || !db.remember( mid ) || !db.save( ) )
		return false;
	auto other   = mid;
	other.land.y = -3.5f;
	other.source = source_t::scan;
	if ( !db.remember( other, false ) || !db.save( ) )
		return false;
	store_t reload;
	reload.select( dir, "moving" );
	for ( float sign : { -1.f, 1.f } ) {
		const auto* chosen = reload.approach( mid.start, { 0.f, sign * 224.f, -148.f }, n, 1.f / 64, false );
		if ( !chosen || chosen->land.y * sign <= 0.f || chosen->source == source_t::legacy )
			return false;
	}
	// A stored wish misses at a changed gap. Only the corrected press lands.
	input_t in{ { .003f, 0, 224, 10, -148, false, false, true }, 1.f / 64, 12.f / 64, .00006f, 0, false, false, false };
	in.learned         = &mid.move;
	in.landing_gap     = .00004f;
	const float target = press( in.start, in.landing_gap, true, in );
	auto r             = search(
        in,
        [ & ]( move_t m, state_t& q ) {
            q        = in.start;
            q.duck   = m.duck;
            q.ground = m.duck && m.into == target;
            return true;
        },
        []( move_t, state_t& ) { return false; } );
	return r.landed && r.move.into != mid.move.into;
}

int main( )
{
	bool ok = guards( );
	ok &= regions( );
	ok &= scan_guards( );
	ok &= scan_cost( true );
	ok &= scan_cost( false );
	const auto dir =
		std::filesystem::temp_directory_path( ) / ( "wc-test-" + std::to_string( std::chrono::steady_clock::now( ).time_since_epoch( ).count( ) ) );
	if ( !std::filesystem::create_directory( dir ) )
		return 1;
	ok &= learning( dir );
	ok &= moving_contacts( dir );
	std::filesystem::remove_all( dir );
	std::printf( "guards, wall projection, scan regions and database: %s\n", ok ? "ok" : "failed" );
	ok &= sweep( 12 );
	ok &= sweep( 64 );
	return ok ? 0 : 1;
}
