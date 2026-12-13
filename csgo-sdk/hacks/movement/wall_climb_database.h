#pragma once

#include "wall_climb_advanced.h"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace n_wall_climb::database
{
	struct pos_t {
		float x, y, z;
		pos_t operator+( pos_t p ) const
		{
			return { x + p.x, y + p.y, z + p.z };
		}
		pos_t operator-( pos_t p ) const
		{
			return { x - p.x, y - p.y, z - p.z };
		}
		pos_t operator*( float scale ) const
		{
			return { x * scale, y * scale, z * scale };
		}
		float dist_sq( pos_t p ) const
		{
			return ( x - p.x ) * ( x - p.x ) + ( y - p.y ) * ( y - p.y ) + ( z - p.z ) * ( z - p.z );
		}
		float dot( pos_t p ) const
		{
			return x * p.x + y * p.y + z * p.z;
		}
	};

	struct point_t {
		pos_t start, land, normal;
		advanced::move_t move;
		std::optional< float > plane = std::nullopt;

		// The player origin is a hull radius away. Project horizontally
		// to keep the feet height, including on tilted and diagonal walls.
		pos_t marker( ) const
		{
			const pos_t xy{ normal.x, normal.y, 0.f };
			const float support = 16.f * ( std::fabs( normal.x ) + std::fabs( normal.y ) );
			const float offset  = plane ? land.dot( normal ) - *plane : support;
			return land - xy * ( offset / xy.dot( xy ) );
		}
		bool valid( ) const
		{
			return land.dot( land ) < 4.e9f && start.dist_sq( land ) <= 64.f * 64.f && std::fabs( normal.dot( normal ) - 1.f ) < 0.01f &&
			       std::fabs( normal.z ) <= 0.35f && std::fabs( move.into ) <= 450.f &&
			       ( !plane || std::fabs( land.dot( normal ) - *plane ) <= 64.f );
		}
	};

	struct pending_t {
		int cmd = -1;
		point_t point{ };

		bool confirmed( int now, bool grounded, pos_t actual ) const
		{
			return cmd >= 0 && now == cmd + 1 && grounded && point.land.dist_sq( actual ) <= 0.25f;
		}
	};

	class store_t
	{
		std::string map;
		std::filesystem::path file;
		std::vector< point_t > points;

		// Encode separators and punctuation, including workshop paths.
		static std::string filename( const std::string& name )
		{
			std::string out      = "wc_";
			constexpr char hex[] = "0123456789abcdef";
			for ( unsigned char c : name ) {
				if ( ( c >= 'A' && c <= 'Z' ) || ( c >= 'a' && c <= 'z' ) || ( c >= '0' && c <= '9' ) || c == '_' || c == '-' )
					out += c;
				else {
					out += '%';
					out += hex[ c >> 4 ];
					out += hex[ c & 15 ];
				}
			}
			return out + ".txt";
		}

	public:
		const auto& entries( ) const
		{
			return points;
		}
		bool current( const char* name ) const
		{
			return name && map == name;
		}

		bool select( const std::filesystem::path& root, const char* name )
		{
			if ( !name || !*name || current( name ) )
				return false;
			map  = name;
			file = root / "wallclimb" / filename( map );
			points.clear( );
			std::ifstream stream( file );
			std::string line;
			while ( std::getline( stream, line ) ) {
				std::istringstream row( line );
				row.imbue( std::locale::classic( ) );
				point_t p{ };
				if ( !( row >> p.start.x >> p.start.y >> p.start.z >> p.land.x >> p.land.y >> p.land.z >> p.normal.x >> p.normal.y >> p.normal.z >>
				        p.move.into >> p.move.duck >> p.move.keys ) )
					continue;
				float distance;
				if ( row >> distance )
					p.plane = distance;
				if ( p.valid( ) )
					points.push_back( p );
			}
			return true;
		}

		// Only compare approaches to the same face. A nearby point around
		// a corner or on a different rung must not hide a usable one.
		const point_t* nearest( pos_t pos, const pos_t* normal = nullptr, float range = 12.f ) const
		{
			const point_t* best = nullptr;
			float distance      = range * range;
			for ( const auto& p : points ) {
				const float d = pos.dist_sq( normal ? p.start : p.land );
				if ( d < distance && ( !normal || normal->dot( p.normal ) > .9999f ) ) {
					distance = d;
					best     = &p;
				}
			}
			return best;
		}

		bool remember( const point_t& p, bool replace = true )
		{
			if ( !p.valid( ) || file.empty( ) )
				return false;
			for ( auto& old : points ) {
				if ( old.land.dist_sq( p.land ) <= 1.f && old.normal.dot( p.normal ) > .9999f ) {
					if ( !replace )
						return false;
					const auto plane = old.plane;
					old              = p;
					if ( !old.plane )
						old.plane = plane;
					return true;
				}
			}
			points.push_back( p );
			return true;
		}

		bool save( ) const
		{
			if ( file.empty( ) )
				return false;
			std::error_code ec;
			std::filesystem::create_directories( file.parent_path( ), ec );
			if ( ec )
				return false;
			auto temp = file;
			temp += ".tmp";
			std::ofstream out( temp );
			out.imbue( std::locale::classic( ) );
			out << std::setprecision( std::numeric_limits< float >::max_digits10 );
			for ( const auto& p : points ) {
				out << p.start.x << ' ' << p.start.y << ' ' << p.start.z << ' ' << p.land.x << ' ' << p.land.y << ' ' << p.land.z << ' ' << p.normal.x
					<< ' ' << p.normal.y << ' ' << p.normal.z << ' ' << p.move.into << ' ' << p.move.duck << ' ' << p.move.keys;
				if ( p.plane )
					out << ' ' << *p.plane;
				out << '\n';
			}
			out.close( );
			if ( !out )
				return false;
			std::filesystem::rename( temp, file, ec );
			return !ec;
		}

		bool clear( bool all_maps )
		{
			if ( file.empty( ) )
				return false;
			const auto source = all_maps ? file.parent_path( ) : file;
			auto backup       = source;
			backup += ".backup-" + std::to_string( std::chrono::system_clock::now( ).time_since_epoch( ).count( ) );
			std::error_code ec;
			if ( std::filesystem::exists( source, ec ) )
				std::filesystem::rename( source, backup, ec );
			if ( ec )
				return false;
			points.clear( );
			return true;
		}
	};
} // namespace n_wall_climb::database
