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
			class Rigid3D : public Joint
			{
			public:
				//constructors
				Rigid3D(void);

				//destructor
				~Rigid3D(void);

				//data
				double mass(double);
				double mass(void) const;

				math::Vec3 center(void) const;
				math::Vec3 center(const math::Vec3&);

				math::Mat3 inertia(void) const;
				math::Mat3 inertia(const math::Mat3&);

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;
				void compute(analysis::Data&) override;
				void create_constraints(void) const override;
				void create_dependencies(void) const override;

				//draw
				void draw_setup(draw::Data&) const override;
				void draw_update(draw::Data&) const override;

				//data
				double m_mass;
				math::Vec3 m_center;
				math::Mat3 m_inertia;
			};
		}
	}
}