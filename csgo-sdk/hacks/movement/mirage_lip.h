#pragma once
#include "wall_climb_database.h"

namespace n_wall_climb::lip
{
	// Infer the local seam from measured contacts. Flat rows alone
	// cannot establish a relationship between height and lateral travel.
	struct line_t {
		database::pos_t low{}, high{};
		float face_x{}, face_y{}, tilt{};
		float yaw( ) const { return std::atan2( tilt, -1.f ) * 57.2957795f; }
		float at_height( float z ) const { return low.y + ( z - low.z ) * ( high.y - low.y ) / ( high.z - low.z ); }
	};

	inline bool fit( const database::store_t& store, database::pos_t pos, line_t& line )
	{
		const database::point_t* seed = nullptr;
		const database::point_t* face = nullptr;
		float nearest = 24.f;
		for ( const auto& p : store.entries( ) ) {
			if ( !p.usable( ) || p.normal.x < .998f || std::fabs( p.land.x - pos.x ) > 1.5f ||
			     std::fabs( p.land.y - pos.y ) > 48.f || std::fabs( p.land.z - pos.z ) > 85.f )
				continue;
			if ( p.normal.y < -.001f && std::fabs( p.normal.z ) < .001f )
				face = &p;
			const float distance = std::fabs( p.land.y - pos.y );
			if ( p.normal.z > .001f && !p.move.duck && distance < nearest ) {
				nearest = distance;
				seed = &p;
			}
		}
		if ( !face || !seed )
			return false;
		line.face_x = face->land.x;
		line.face_y = face->land.y;
		line.tilt = -face->normal.y / face->normal.x;
		line.low = line.high = seed->land;
		for ( const auto& p : store.entries( ) ) {
			const auto d = p.land - seed->land;
			if ( !p.usable( ) || p.move.duck || p.normal.dot( seed->normal ) < .99999f ||
			     std::fabs( d.x ) > .5f || std::fabs( d.y ) > 10.f || std::fabs( d.y ) < .5f )
				continue;
			const float slope = d.z / d.y;
			if ( slope < .5f || slope > 1.f )
				continue;
			if ( p.land.z < line.low.z )
				line.low = p.land;
			if ( p.land.z > line.high.z )
				line.high = p.land;
		}
		return line.high.z - line.low.z > .5f;
	}

	inline advanced::move_t guide( const line_t& line, float dt, float x, float y, float z, float vx, float vy, float vz, float accel, float gravity )
	{
		const float gap = x - line.face_x - line.tilt * ( y - line.face_y );
		const float close = std::clamp( ( gap - .045f ) / dt, -4.f, 15.f );
		const float forward = ( z > line.high.z + 24.f || vz > 0.f ) ? std::clamp( close + vx - line.tilt * vy, -30.f, 30.f ) / accel : .5f / accel;
		const float home = ( line.low.y + line.high.y ) * .5f;
		float desired = std::clamp( ( home - y ) * 5.f, -29.f, 29.f );
		float best = 1.e6f;
		if ( vz <= 0.f ) {
			for ( int k = 1; k <= 32; ++k ) {
				const float t = k * dt;
				const float end = z + ( vz - .5f * gravity * t ) * t;
				if ( end < line.low.z - 1.5f )
					break;
				if ( end > line.high.z + .5f )
					continue;
				const float target = line.at_height( end );
				const float speed = ( target - y ) / t;
				const float excess = std::max( 0.f, std::fabs( speed ) - std::max( 29.f, std::copysign( 1.f, speed ) * vy ) );
				const float cost = std::fabs( speed - vy ) + 8.f * excess + .1f * std::fabs( target - home );
				if ( cost < best ) {
					best = cost;
					desired = speed;
				}
			}
		}
		float side = ( desired - vy ) / accel;
		// AirAccelerate also caps the step by wish speed minus current
		// projected speed. A weak press along existing travel can add zero.
		if ( std::fabs( vy ) > 15.f && side * vy > 0.f && std::fabs( side ) < std::fabs( desired ) )
			side = desired;
		return { forward, false, false, std::clamp( side, -440.f, 440.f ) };
	}
}
