//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//Test
#include "FEA/Test/inc/Beam2D.hpp"
#include "FEA/Test/inc/Beam3D.hpp"
#include "FEA/Test/inc/Rigid2D.hpp"
#include "FEA/Test/inc/Rigid3D.hpp"

int main(void)
{
	try
	{
		//beam2D elastic
		// test::beam2D::elastic::lee_frame();
		test::beam2D::elastic::deep_arch();
		// test::beam2D::elastic::euler_pinned();
		// test::beam2D::elastic::square_frame();
		// test::beam2D::elastic::euler_clamped();
		// test::beam2D::elastic::pinched_ring();
		// test::beam2D::elastic::diamond_frame();
		// test::beam2D::elastic::euler_cantilever();
		// test::beam2D::elastic::simply_supported();
		// test::beam2D::elastic::cantilever_force();
		// test::beam2D::elastic::cantilever_bending();
		// test::beam2D::elastic::timoshenko_cantilever();
		// //beam2D inelastic
		// test::beam2D::inelastic::pinned_force();
		// test::beam2D::inelastic::pinned_bending();
		// test::beam2D::inelastic::cantilever_force();
		// test::beam2D::inelastic::cantilever_bending();
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	return EXIT_SUCCESS;
}