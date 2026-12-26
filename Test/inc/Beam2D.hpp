#pragma once

namespace test
{
	namespace beam2D
	{
		void test(void);
		namespace static_nonlinear
		{
			namespace elastic
			{
				void lee_frame(void);
				void deep_arch(void);
				void euler_pinned(void);
				void square_frame(void);
				void euler_clamped(void);
				void pinched_ring(void);
				void diamond_frame(void);
				void honeycomb_grid(void);
				void euler_cantilever(void);
				void simply_supported(void);
				void cantilever_force(void);
				void cantilever_bending(void);
				void timoshenko_cantilever(void);
			}
			namespace inelastic
			{
				void pinned_force(void);
				void pinned_bending(void);
				void cantilever_force(void);
				void cantilever_bending(void);
			}
		}
		namespace dynamic_nonlinear
		{
			void spin_up(void);
			void flying_beam(void);
			void free_flight(void);
			void flying_spaghetti(void);
			void robot_arm_torque(void);
			void cantilever_impulse(void);
			void robot_arm_rotation(void);
			void pinned_axial_load(void);
			void parametric_resonance(void);
			void unrolling_cantilever(void);
		}
	}
}