//std
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

//Test
#include "FEA/Test/inc/Beam2D.hpp"
#include "FEA/Test/inc/Beam3D.hpp"
#include "FEA/Test/inc/Rigid2D.hpp"
#include "FEA/Test/inc/Rigid3D.hpp"
#include "FEA/Test/inc/Truss2D.hpp"
#include "FEA/Test/inc/Truss3D.hpp"

int main(void)
{
	try
	{
		//test
		test::truss2D::dynamic_nonlinear::von_mises_snap_through();
	}
	catch(const std::exception& exception)
	{
		printf("%s\n", exception.what());
	}
	return EXIT_SUCCESS;
}