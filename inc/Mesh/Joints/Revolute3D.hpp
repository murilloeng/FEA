#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"

//FEA
#include "FEA/inc/Mesh/Joints/Joint.hpp"

namespace fea
{
	namespace mesh
	{
		namespace joints
		{
			class Revolute3D : public Joint
			{
			public:
				//constructors
				Revolute3D(void);

				//destructor
				~Revolute3D(void);

				//data
				math::Vec3& axis(void);
				const math::Vec3& axis(void) const;

				double friction_moment(double);
				double friction_moment(void) const;

				double friction_stiffness(double);
				double friction_stiffness(void) const;

				double friction_hardening(double);
				double friction_hardening(void) const;

				//moment: friction moment about the axis on the second node
				double moment(void) const;

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;
				void start(void) override;
				void update(void) override;
				void restore(void) override;
				void compute(analysis::Data&) override;
				void create_constraints(void) const override;
				void create_dependencies(void) const override;

				//geometry
				bool offset(void) const;

				//draw
				void draw_setup(draw::Data&) const override;
				void draw_update(draw::Data&) const override;

				//data
				math::Vec3 m_axis;
				double m_friction_moment;
				double m_friction_stiffness;
				double m_friction_hardening;

				double m_moment;
				double m_angle_old, m_angle_new;
				double m_slip_old, m_slip_new;
				double m_slip_total_old, m_slip_total_new;
			};
		}
	}
}