#pragma once
#include "wall_climb_database.h"

class c_user_cmd;

namespace n_wall_climb::scan
{
	using database::pos_t;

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

	struct region_t {
		static constexpr size_t offset_count = 5;
		pos_t first{ }, normal{ }, along{ }, up{ };
		int corners = 0, columns = 0, rows = 0, cursor = 0, added = 0;
		float width = 0.f, height = 0.f;
		bool busy = false;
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
			const auto d  = p - first;
			const float w = d.dot( along );
			if ( n.dot( normal ) < .995f || std::fabs( d.dot( normal ) ) > 1.f || std::fabs( w ) < 1.f || std::fabs( d.z ) < 1.f )
				return false;
			width   = w;
			height  = d.z;
			columns = 1 + static_cast< int >( std::ceil( std::fabs( width ) / 2.f ) );
			rows    = 1 + static_cast< int >( std::ceil( std::fabs( height ) ) );
			corners = 2;
			return true;
		}

		pos_t at( float u, float v ) const
		{
			return first + along * ( width * u ) + up * ( height * v );
		}
		bool contains( pos_t p ) const
		{
			const auto d  = p - first;
			const float u = d.dot( along );
			return corners == 2 && std::fabs( d.dot( normal ) ) <= 1.f && u >= std::min( 0.f, width ) - .05f && u <= std::max( 0.f, width ) + .05f &&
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
