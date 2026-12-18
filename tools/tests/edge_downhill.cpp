#include "../../csgo-sdk/hacks/movement/edge_downhill.h"
#include <cstdio>
int main( )
{
	float speed, lateral, gap;
	int ground, rate;
	while ( scanf( "%f%f%f%d%d", &speed, &lateral, &gap, &ground, &rate ) == 5 ) {
		auto w = n_es::downhill::steer( speed, lateral, gap, ground != 0, 1.f / rate );
		printf( "%.9g %.9g\n", w.forward, w.out );
		fflush( stdout );
	}
}
