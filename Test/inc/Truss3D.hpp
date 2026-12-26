#pragma once

namespace test
{
	namespace truss3D
	{
		namespace static_nonlinear
		{
			void single(void);
			void pyramid(void);
			void star_dome(void);
			void space_truss(void);
		}
		namespace dynamic_nonlinear
		{
			void hanging_chain(void);
			void skipping_rope(void);
			void tumbling_body(void);
			void conical_pendulum(void);
			void spherical_pendulum(void);
			void tensegrity_simplex(void);
			void star_dome_snap_through(void);
		}
	}
}