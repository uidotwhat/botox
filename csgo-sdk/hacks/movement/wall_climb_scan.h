#pragma once
#include "wall_climb_database.h"

class c_user_cmd;

namespace n_wall_climb::scan
{
	using database::pos_t;

	// Source can flag ground up to two units above a sloping floor.
	// Shift the full footprint away from the seam before checking it.
	inline bool floor_hit( float dz, float normal_z )
	{
		return normal_z >= .7f && dz >= -3.5f && dz <= 2.f;
	}
	bool broad_support( pos_t land, pos_t normal );
	bool reject_marker( pos_t land, pos_t normal );

	// A top edge can pass the outward floor probes. Require more of the
	// same wall above a marker so an ordinary vault is not learned.
	inline bool matching_face( pos_t n, pos_t hit, bool solid, float fraction )
	{
		return !solid && fraction > 0.f && fraction < 1.f && n.dot( hit ) >= .95f;
	}

	inline float stance_lift( bool from_duck, bool to_duck )
	{
		return from_duck == to_duck ? 0.f : to_duck ? 9.f : -9.f;
	}

	inline advanced::input_t approach_input( pos_t approach, pos_t velocity, pos_t axis, pos_t n, float plane,
	                                         float height, float lift, float dt, float pin, float accel )
	{
		const float z = approach.z + ( velocity.z + pin ) * dt + lift;
		advanced::input_t in{};
		in.dt = dt;
		in.accel = std::max( .001f, accel );
		in.start.closing = -velocity.dot( axis );
		// Avoid float cancellation at map coordinates where a single
		// representable step can determine whether the hull catches.
		const double dot = double( approach.x ) * n.x + double( approach.y ) * n.y + double( z ) * n.z;
		const double support = 16. * ( std::fabs( double( n.x ) ) + std::fabs( double( n.y ) ) ) -
		                       std::min( 0., double( n.z ) * height );
		in.start.gap = static_cast< float >( ( dot - plane - support ) / ( axis.x * n.x + axis.y * n.y ) );
		return in;
	}

	inline bool valid_contact( const database::point_t& point, bool crouch_transition, float rise = 0.f )
	{
		// A rising catch is possible near the apex. Require the measured
		// rise after subtracting the airborne crouch offset, never just
		// a grounded spawn or an unchanged position.
		const float drop = point.start.z + stance_lift( point.move.duck != crouch_transition, point.move.duck ) - point.land.z;
		return point.valid( ) && ( rise > 0.f ? drop < -.1f && std::fabs( drop + rise ) <= .125f : drop > .1f && drop < 10.f );
	}

	// Sparse airborne samples complement the vertical sweep. Test both
	// phases even on a one-column selection. A short circuit here means
	// the engine already proved a jump from this cell.
	template < class Try >
	bool airborne( int column, int row, bool displacement, Try attempt )
	{
		const int phase = column / 4 + row / 2;
		const float speed = phase & 1 ? 270.f : 250.f;
		const float sign = ( phase & 2 ) ? 1.f : -1.f;
		const float run = sign * speed;
		// Moving, standing, angled brush catches and slow, crouching
		// displacement catches occur without a vertical trace hit.
		if ( attempt( false, false, run, 148.f ) || attempt( false, false, -run, -64.f ) ||
		     attempt( true, true, run, 148.f ) || attempt( true, true, -run, -64.f ) )
			return true;
		// Near-flush vertical rise followed by a neutral standing tick.
		// A stopped rise must still ground and jump before it is recorded.
		if ( attempt( false, false, 0.f, -67.5f, true ) )
			return true;
		if ( !displacement )
			return attempt( true, true, 224.f * sign, 148.f ) || attempt( true, true, -224.f * sign, 148.f );
		// Slow vertical catches can be just four float steps off the face.
		return attempt( false, false, 0.f, 128.f ) || attempt( false, false, 0.f, -64.f ) ||
		       attempt( true, true, -run, 148.f ) || attempt( true, true, 64.f * sign, -64.f ) ||
		       attempt( true, true, 8.f * sign, 96.f ) || attempt( true, true, 0.f, -64.f ) ||
		       attempt( false, true, -8.f * sign, 128.f ) || attempt( true, false, -run, 148.f );
	}

	inline float sample_gap( float grid, bool displacement, float along, bool duck, bool flip, bool stop )
	{
		return grid * ( displacement && !along && !duck && !flip && !stop ? 4.f : .5f );
	}

	// The ray can see a recessed triangle with another face touching the
	// player's shoulders. Stay local to the same wall and find the nearest
	// clear hull, rather than starting inside or jumping across an obstacle.
	template < class Clear >
	float clear_offset( Clear clear )
	{
		if ( clear( 0.f ) )
			return 0.f;
		float lo = 0.f, hi = .0625f;
		while ( !clear( hi ) ) {
			lo = hi;
			hi *= 4.f;
			if ( hi > 1.f )
				return -1.f;
		}
		for ( int i = 0; i < 13; ++i ) {
			const float mid = ( lo + hi ) * .5f;
			( clear( mid ) ? hi : lo ) = mid;
		}
		return hi;
	}

	// Each stance and horizontal offset has its own vertical sweep. Never
	// reuse an empty interval across different coordinates, even one ULP.
	struct lane_t {
		pos_t top{ };
		float lowest = 1.f;
		int retry    = 0;

		template< class Sweep >
		bool needs_probe( pos_t start, float bottom, Sweep sweep )
		{
			if ( start.x == top.x && start.y == top.y && start.z <= top.z && start.z >= lowest )
				return false;
			if ( retry > 0 ) {
				--retry;
				return true;
			}
			const float depth = std::min( 64.f, start.z - bottom + 2.25f );
			if ( depth < 5.f )
				return true;
			// A short trace runs 2 units below the feet. Recheck that whole
			// neighborhood at a hit, including a margin for trace rounding.
			top    = start;
			lowest = sweep( depth ) + 2.125f;
			if ( start.z >= lowest )
				return false;
			retry = 3;
			return true;
		}
	};

	struct stats_t {
		int faces = 0, rejected = 0, lips = 0, floors = 0, attempts = 0, blocked = 0, early = 0;
		int missed = 0, outside = 0, jump_failed = 0, duplicate = 0, moving = 0, chunks = 0;
		int recovered = 0, rising = 0, fast = 0;
	};

	struct region_t {
		static constexpr size_t offset_count = 5;
		pos_t first{ }, normal{ }, along{ }, up{ };
		int corners = 0, columns = 0, rows = 0, cursor = 0, added = 0;
		size_t replay_cursor = 0;
		float width = 0.f, height = 0.f;
		bool busy = false;
		stats_t stats{};
		lane_t lanes[ 2 ][ offset_count ]{ };

		bool select( pos_t p, pos_t n )
		{
			if ( corners != 1 ) {
				*this              = { };
				first              = p;
				normal             = n;
				const float length = std::hypot( n.x, n.y );
				along              = { n.y / length, -n.x / length, 0.f };
				const float tilt   = -n.z / ( length * length );
				up                 = { n.x * tilt, n.y * tilt, 1.f };
				corners            = 1;
				return true;
			}
			// Only the first corner defines the plane. Trim and pipes can
			// supply a completely different normal at the second corner.
			const auto d = p - first;
			const auto span = []( float value ) { return std::copysign( std::max( 1.f, std::fabs( value ) ), value ); };
			width = span( d.dot( along ) );
			height = span( d.z );
			columns = 1 + static_cast< int >( std::ceil( std::fabs( width ) / 2.f ) );
			rows    = 1 + static_cast< int >( std::ceil( std::fabs( height ) ) );
			corners = 2;
			return true;
		}

		pos_t at( float u, float v ) const
		{
			return first + along * ( width * u ) + up * ( height * v );
		}
		// Supplement the original rectangle-relative probes with a fixed
		// two-unit lattice. Redrawing a corner should not move every trial.
		pos_t anchored( pos_t p ) const
		{
			const float lateral = p.dot( along );
			const float ds = 2.f * std::round( lateral * .5f ) - lateral;
			const float dz = 2.f * std::round( p.z * .5f ) - p.z;
			const auto q = p + along * ds + up * dz;
			return contains( q ) ? q : p;
		}
		pos_t standing_sample( pos_t p ) const
		{
			const float lateral = p.dot( along );
			const auto q = p + along * ( 2.f * std::round( lateral * .5f ) - lateral ) + up * ( std::round( p.z ) - p.z );
			return contains( q ) ? q : p;
		}
		bool contains( pos_t p ) const
		{
			const auto d  = p - first;
			const float u = d.dot( along );
			return corners == 2 && std::fabs( d.dot( normal ) ) <= 6.f && u >= std::min( 0.f, width ) - .05f && u <= std::max( 0.f, width ) + .05f &&
			       d.z >= std::min( 0.f, height ) - .05f && d.z <= std::max( 0.f, height ) + .05f;
		}
		int total( ) const
		{
			return columns * rows;
		}
		bool begin( )
		{
			if ( corners != 2 )
				return false;
			cursor = added = 0;
			replay_cursor = 0;
			stats = {};
			busy           = true;
			return true;
		}
		pos_t next( )
		{
			// Visit the same samples in descending columns so clear sweeps
			// can cover multiple rows without storing a cache for the whole wall.
			const int col = cursor / rows, step = cursor % rows;
			if ( !step )
				for ( auto& stance : lanes )
					for ( auto& lane : stance )
						lane = { };
			const int row = height > 0.f ? rows - 1 - step : step;
			busy          = ++cursor < total( );
			return at( static_cast< float >( col ) / ( columns - 1 ), static_cast< float >( row ) / ( rows - 1 ) );
		}
	};

	// Uses the Pixel Finder's collision probes and a private copy of the input.
	void update( const c_user_cmd* cmd );
	void advance( const c_user_cmd& cmd, region_t& region, database::store_t& store );
} // namespace n_wall_climb::scan
