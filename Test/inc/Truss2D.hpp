#pragma once

namespace test
{
	namespace truss2D
	{
		namespace static_nonlinear
		{
			void single(void);
			void von_mises(void);
			void von_mises_snap_back(void);
			void von_mises_snap_through(void);
		}
		namespace dynamic_linear
		{
			void axial_wave(void);
		}
		namespace dynamic_nonlinear
		{
			void double_pendulum(void);
			void single_pendulum(void);
			void elastic_pendulum(void);
			void kapitza_pendulum(void);
			void von_mises_snap_through(void);
		}
	}
}