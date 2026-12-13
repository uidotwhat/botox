#pragma once
#include "wall_climb_database.h"

class c_user_cmd;

namespace n_wall_climb::scan
{
	using database::pos_t;
	struct region_t {
		pos_t first{ }, normal{ }, along{ }, up{ };
		int corners = 0, columns = 0, rows = 0, cursor = 0, added = 0;
		float width = 0.f, height = 0.f;
		bool busy = false;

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
			const int i = cursor++;
			busy        = cursor < total( );
			return at( static_cast< float >( i % columns ) / ( columns - 1 ), static_cast< float >( i / columns ) / ( rows - 1 ) );
		}
	};

	// Uses the Pixel Finder's collision probes and a private copy of the input.
	void update( const c_user_cmd* cmd );
	void advance( const c_user_cmd& cmd, region_t& region, database::store_t& store );
} // namespace n_wall_climb::scan
