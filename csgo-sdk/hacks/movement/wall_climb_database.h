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

	enum class source_t { legacy, scan, live };

	struct point_t {
		pos_t start, land, normal;
		advanced::move_t move;
		std::optional< float > plane = std::nullopt;
		source_t source = source_t::legacy;
		// Runtime-only. Keep old records on disk so reopening a map can
		// recheck its geometry without permanently removing user data.
		bool floor = false;

		bool usable( ) const
		{
			// Old scans sometimes started already grounded. Keep these records
			// on disk but don't guide a jump to one until it is revalidated.
			return !floor && ( source != source_t::legacy || move.keys || move.into != 0.f || start.dist_sq( land ) > 1.e-8f );
		}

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
			       std::fabs( normal.z ) <= 0.35f && std::fabs( move.into ) <= 450.f && std::fabs( move.side ) <= 450.f &&
			       ( !plane || std::fabs( land.dot( normal ) - *plane ) <= 64.f );
		}
	};

	// Measured 64-tick crossing, also replayed by the finder before saving.
	inline const point_t mirage_mid{ { -911.214966f, -265.690094f, -54.40448f }, { -911.254028f, -269.596161f, -56.8146362f },
	                                 { .999950051f, -.00999950059f, 0.f }, { .676606f, false }, -924.673889f, source_t::scan };

	struct pending_t {
		int cmd = -1;
		point_t point{ };

		bool confirmed( int now, bool grounded, pos_t actual ) const
		{
			return cmd >= 0 && now == cmd + 1 && grounded && point.land.dist_sq( actual ) <= 0.25f;
		}
		bool launched( int now, bool grounded, pos_t actual, float vz ) const
		{
			return cmd >= 0 && now == cmd + 1 && !grounded && vz > 100.f && actual.z > point.land.z;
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
		template < class IsFloor >
		void check_support( IsFloor is_floor )
		{
			for ( auto& p : points )
				p.floor = is_floor( p.land, p.normal );
		}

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
				if ( row >> distance ) {
					p.plane = distance;
					int kind;
					if ( row >> kind && ( kind == 1 || kind == 2 ) ) {
						p.source = static_cast< source_t >( kind );
						row >> p.move.side;
					}
				}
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
				if ( d < distance && p.usable( ) && ( !normal || normal->dot( p.normal ) > .9999f ) ) {
					distance = d;
					best     = &p;
				}
			}
			return best;
		}

		// Use a confirmed foothold on this face for a slow vertical approach.
		// Stay on this rung until the player has jumped from it.
		const point_t* vertical_target( pos_t origin, pos_t normal, float ground_z, float vz = 0.f, float gravity = 800.f, float along = 0.f ) const
		{
			const point_t* best = nullptr;
			float score = 1.e9f;
			const auto consider = [ & ]( const point_t& p ) {
				if ( !p.usable( ) || p.source == source_t::legacy || normal.dot( p.normal ) < .999f )
					return;
				const auto d = p.land - origin;
				const float lateral = normal.x * d.y - normal.y * d.x;
				if ( p.land.z <= ground_z + 2.f && !( ground_z > p.land.z + 4.f && vz < 0.f && d.z <= 0.f ) )
					return;
				if ( std::fabs( along ) > 32.f && lateral * along <= 0.f )
					return;
				if ( std::fabs( lateral ) > 32.f || std::fabs( d.x * normal.x + d.y * normal.y ) > 2.f ||
				     d.z < -64.f || d.z > 65.f )
					return;
				if ( std::fabs( lateral ) > 4.f ) {
					// Only start a long correction when the ballistic arc
					// leaves enough time to arrive before descending past it.
					const float disc = vz * vz - 2.f * gravity * ( d.z - 9.f );
					const float speed = std::max( 29.f, std::fabs( along ) );
					if ( gravity <= 0.f || disc < 0.f || ( vz + std::sqrt( disc ) ) * speed < gravity * std::fabs( lateral ) )
						return;
				}
				const float cost = std::fabs( lateral ) + .1f * std::fabs( d.z ) + ( d.z > 0.f && vz < 0.f ? 12.f : 0.f );
				if ( cost < score ) {
					score = cost;
					best = &p;
				}
			};
			for ( const auto& p : points )
				consider( p );
			// A stock Mirage running contact reproduced on the dedicated
			// server. Use as an approach hint only, never add a marker or
			// skip prediction when a local scan missed the narrow seam.
			if ( !best && map == "de_mirage" )
				consider( mirage_mid );
			return best;
		}

		// Prefer a landing on the player's path. A nearby start can belong
		// to a crouch transition or a pass in the opposite direction.
		const point_t* approach( pos_t origin, pos_t velocity, pos_t normal, float dt, bool duck ) const
		{
			const auto end = origin + velocity * dt;
			const point_t* best = nullptr;
			float score = 1.e9f;
			for ( const auto& p : points ) {
				if ( !p.usable( ) || normal.dot( p.normal ) < .995f )
					continue;
				const auto delta = p.land - end;
				const float horizontal = delta.x * delta.x + delta.y * delta.y;
				const float dz = delta.z - ( p.move.duck == duck ? 0.f : p.move.duck ? 9.f : -9.f );
				if ( horizontal > 144.f || std::fabs( dz ) > 14.f )
					continue;
				const float cost = horizontal + dz * dz + ( p.source == source_t::live ? 0.f : p.source == source_t::scan ? 1.f : 4.f );
				if ( cost < score ) {
					score = cost;
					best = &p;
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
					if ( !replace && old.usable( ) && !( p.source == source_t::scan && old.source == source_t::legacy && old.move.into == 0.f &&
					     old.start.x == old.land.x && old.start.y == old.land.y ) )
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
				if ( p.plane ) {
					out << ' ' << *p.plane << ' ' << static_cast< int >( p.source );
					if ( p.move.side != 0.f )
						out << ' ' << p.move.side;
				}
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
