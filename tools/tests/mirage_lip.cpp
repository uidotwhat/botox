#include "../../csgo-sdk/hacks/movement/mirage_lip.h"
#include <cstdio>

int main( )
{
	float x, y, z, vx, vy, vz;
	while ( scanf( "%f%f%f%f%f%f", &x, &y, &z, &vx, &vy, &vz ) == 6 ) {
		auto m = n_wall_climb::lip::guide( x, y, z, vx, vy, vz, 12.f / 64.f, 800.f );
		printf( "%.9g %.9g %.9g\n", m.into, m.side, n_wall_climb::lip::yaw );
		fflush( stdout );
	}
}
