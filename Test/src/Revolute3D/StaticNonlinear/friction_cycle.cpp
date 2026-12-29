//std
#include <cmath>

//Test
#include "FEA/Test/inc/Revolute3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Joints/Type.hpp"
#include "FEA/inc/Mesh/Joints/Revolute3D.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Supports/Support.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/StaticNonlinear.hpp"

/*
	Stick-slip cycles of a hinge with friction. The hinge is at the end of a shaft and its other side has a prescribed
	rotation, whose amplitude is larger than half a turn. The shaft and the hinge are springs in series while the hinge
	sticks, and the moment is the one of the friction while it slips. The torsion of the shaft measures this moment.
*/

//data
static const double A = 4.00e+00;
static const double L = 1.00e+00;
static const double d = 1.00e-01;
static const double k = 2.00e+00;
static const double my = 1.00e+00;
static const double GJ = 1.00e+00;
static const double EI = 1.00e+05;

static double rotation(double t)
{
	return A * sin(4 * M_PI * t);
}
static double moment(double t)
{
	const double q = rotation(t);
	const double p = fmod(2 * t, 1);
	const double ks = k * GJ / (k * L + GJ);
	return 
		t < 0.125 ? fmin(ks * q, +my) :
		p > 0.25 && p < 0.75 ? fmax(+my - ks * (A - q), -my) : fmin(-my + ks * (A + q), +my);
}

void test::revolute3D::static_nonlinear::friction_cycle(void)
{
	//data
	fea::Model model;
	sections::Generic section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//types
	typedef fea::mesh::nodes::DOF dof;
	typedef fea::mesh::joints::Type joint;
	typedef fea::mesh::elements::Type element;
	//nodes: shaft and the other side of the hinge
	model.mesh()->create_node(0, 0, 0);
	model.mesh()->create_node(L, 0, 0);
	model.mesh()->create_node(L + d, 0, 0);
	//joints
	model.mesh()->create_joint(joint::Revolute3D, {1, 2});
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->friction_moment(my);
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->friction_stiffness(k);
	((fea::mesh::joints::Revolute3D*) model.mesh()->joint(0))->axis() = math::Vec3(1, 0, 0);
	//elements
	section.area(1);
	section.inertia(0, 1);
	section.inertia(1, 1);
	material.elastic_modulus(EI);
	section.torsion_constant(2 * GJ / EI);
	model.mesh()->create_element(element::Beam3D, {0, 1});
	((fea::mesh::elements::Beam3D*) model.mesh()->element(0))->section(&section);
	((fea::mesh::elements::Beam3D*) model.mesh()->element(0))->material(&material);
	//supports: clamp and prescribed rotation
	model.boundary()->create_support(0, dof::Rotation_1);
	model.boundary()->create_support(0, dof::Rotation_2);
	model.boundary()->create_support(0, dof::Rotation_3);
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	model.boundary()->create_support(2, dof::Rotation_1);
	model.boundary()->create_support(2, dof::Rotation_2);
	model.boundary()->create_support(2, dof::Rotation_3);
	model.boundary()->support(6)->state(rotation);
	//setup: there are no loads
	model.analysis()->solver_static_nonlinear()->enable();
	model.analysis()->solver_static_nonlinear()->silent(true);
	model.analysis()->solver_static_nonlinear()->step_max(400);
	model.analysis()->solver_static_nonlinear()->watch_dof().node(1);
	model.analysis()->solver_static_nonlinear()->watch_dof().dof(dof::Rotation_1);
	model.analysis()->solver_static_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Revolute 3D/Static Nonlinear/Friction Cycle");
	model.analysis()->solver_static_nonlinear()->save("Test/data/Revolute 3D/Static Nonlinear/Friction Cycle/data.txt", {
		{1, dof::Rotation_1}
	});
	//validator: rotation of the shaft
	validator.create_item();
	validator.item(0)->function([](double t){ return moment(t) * L / GJ; });
	validator.item(0)->load_numeric("Test/data/Revolute 3D/Static Nonlinear/Friction Cycle/data.txt", 2, 0);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Revolute 3D/Static Nonlinear/Friction Cycle/plot.gp");
}