//std
#include <cmath>

//Test
#include "FEA/Test/inc/Rigid3D.hpp"

//Math
#include "Math/inc/Groups/ASO3.hpp"
#include "Math/inc/Groups/GSO3.hpp"
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Rigid3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

/*
	Free flight of a symmetric top, made of one rigid joint with mass and inertia. The nodes are away from the center of
	mass, which moves with a constant velocity, while the axis of the top turns around the angular momentum. The rotation
	is the product of the precession, around the vertical, and of the spin, around the initial axis of the top.
*/

//data
static const double T = 2.00e+00;
static const double M = 2.00e+00;
static const double J1 = 3.00e-01;
static const double J3 = 1.00e-01;
static const double H = 2.00e+00;
static const double q = M_PI / 6;
static const math::Vec3 z(0, 0, 1);
static const math::Vec3 s(sin(q), 0, cos(q));
static const math::Vec3 c(2.00e-01, 1.00e-01, 4.00e-01);
static const math::Vec3 d(5.00e-01, 3.00e-01, 1.00e-01);
static const math::Vec3 v(1.00e+00, 5.00e-01, 0.00e+00);

//displacement of a point with a given position relative to the center of mass
static math::Vec3 displacement(double t, const math::Vec3& r)
{
	const double wp = H / J1;
	const double ws = H * cos(q) * (1 / J3 - 1 / J1);
	const math::Mat3 R = math::ASO3(wp * t * z).exp().matrix() * math::ASO3(ws * t * s).exp().matrix();
	return t * v + R * r - r;
}

void test::rigid3D::dynamic_nonlinear::free_top(void)
{
	//data
	fea::Model model;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	const dof dofs[] = {dof::Translation_1, dof::Translation_2, dof::Translation_3};
	const dof dofr[] = {dof::Rotation_1, dof::Rotation_2, dof::Rotation_3};
	//nodes
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(d.data());
	//joints
	model.mesh()->create_joint(joint::Rigid3D, {0, 1});
	((fea::mesh::joints::Rigid3D*) model.mesh()->joint(0))->mass(M);
	((fea::mesh::joints::Rigid3D*) model.mesh()->joint(0))->center(c);
	((fea::mesh::joints::Rigid3D*) model.mesh()->joint(0))->inertia(J1 * math::Mat3().eye() + (J3 - J1) * s.outer());
	//initials
	const math::Vec3 w = H / J1 * z + H * cos(q) * (1 / J3 - 1 / J1) * s;
	const math::Vec3 v0 = v - w.cross(c);
	const math::Vec3 v1 = v + w.cross(d - c);
	for(uint32_t i = 0; i < 3; i++)
	{
		model.boundary()->create_initial(0, dofr[i], 0, w[i]);
		model.boundary()->create_initial(0, dofs[i], 0, v0[i]);
		model.boundary()->create_initial(1, dofs[i], 0, v1[i]);
	}
	//setup: there are no loads
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(4000);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Rigid 3D/Dynamic Nonlinear/Free Top");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/data.txt", {
		{0, dof::Translation_1}, {0, dof::Translation_2}, {0, dof::Translation_3},
		{1, dof::Translation_1}, {1, dof::Translation_2}, {1, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 6; i++)
	{
		validator.create_item();
		validator.item(i)->load_numeric("Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/data.txt", 18, 3 * i);
		validator.item(i)->function([i](double t){ return displacement(t, i < 3 ? -c : d - c)[i % 3]; });
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Rigid 3D/Dynamic Nonlinear/Free Top/plot.gp");
}