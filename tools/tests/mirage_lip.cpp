#include "../../csgo-sdk/hacks/movement/mirage_lip.h"
#include <cstdio>

int main( int argc, char** argv )
{
	n_wall_climb::database::store_t db;
	db.select( argc > 1 ? argv[1] : "C:/botox", "de_mirage" );
	float x, y, z, vx, vy, vz;
	while ( scanf( "%f%f%f%f%f%f", &x, &y, &z, &vx, &vy, &vz ) == 6 ) {
		n_wall_climb::lip::line_t line{};
		if ( !n_wall_climb::lip::fit( db, { x, y, z }, line ) ) return 2;
		auto m = n_wall_climb::lip::guide( line, 1.f / 64, x, y, z, vx, vy, vz, 12.f / 64.f, 800.f );
		printf( "%.9g %.9g %.9g\n", m.into, m.side, line.yaw( ) );
		fflush( stdout );
	}
}
