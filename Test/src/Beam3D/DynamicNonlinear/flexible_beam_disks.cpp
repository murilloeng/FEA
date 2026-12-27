//std
#include <cmath>

//Test
#include "FEA/Test/inc/Beam3D.hpp"

//Sections
#include "Sections/inc/Generic.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Beam3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"
#include "FEA/inc/Boundary/Loads/Node.hpp"
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;

/*
	Straight beam with a rigid disk at each end, flying freely. It is set into motion by a force at its lower end and by a
	couple of opposite out of plane forces at both ends, which grow until t = 2.5 and vanish at t = 5.
	Proposed by Ibrahimbegovic and Al Mikdad, "Finite rotations in dynamics of beams and implicit time-stepping schemes",
	Int. J. Numer. Meth. Engng. 41, 781-814, 1998.
	Data and published curves: Le, "Nonlinear dynamics of flexible structures using corotational beam elements", PhD
	thesis, KTH and INSA Rennes, 2013, section 3.4. The curves were extracted from the vector figure 3.3.
	The disks are thin beam elements with the mass and the rotational inertia of the disk. Neither of the
	references gives the axes of this inertia. Their curves are only recovered with the largest one, 200, around the
	global x axis, so the disks are normal to x and not to the beam.
	The rotational inertia of the beam is not the one of a section with these stiffnesses. The difference is given by a
	second layer of elements with rotational inertia and almost no stiffness or mass.
*/

//data
static const uint32_t ne = 10;
static const uint32_t ns = 300;
static const double a = 6.00e+00;
static const double b = 8.00e+00;
static const double h = 1.00e-02;
static const double T = 3.00e+01;
static const double J = 1.00e+01;
static const double M = 1.00e+01;
static const double I = 1.00e+02;
static const double Fx = 2.00e+01;
static const double Fz = 1.00e+01;
static const double EA = 1.00e+04;
static const double EI = 5.00e+02;

void test::beam3D::dynamic_nonlinear::flexible_beam_disks(void)
{
	//data
	fea::Model model;
	sections::Generic beam, disk, layer;
	math::validation::Validator validator;
	materials::Uniaxial beam_material, disk_material, layer_material;
	const auto time_function = [](double t){ return fmax(1 - fabs(t / 2.50 - 1), 0); };
	//nodes: outer faces of the disks at the extremities
	model.mesh()->create_node(-h, b, 0);
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * a / ne, b - i * b / ne, 0);
	}
	model.mesh()->create_node(a + h, 0, 0);
	//sections
	beam.area(1);
	beam.shear_area(0, 2);
	beam.shear_area(1, 2);
	beam.inertia(0, EI / EA);
	beam.inertia(1, EI / EA);
	beam.torsion_constant(EI / EA * 2);
	disk.area(1);
	disk.shear_area(0, 2);
	disk.shear_area(1, 2);
	disk.inertia(0, I / M);
	disk.inertia(1, I / M);
	disk.torsion_constant(I / M * 2);
	layer.inertia(0, 1);
	layer.inertia(1, 1);
	layer.area(1.00e-09);
	layer.shear_area(0, 1.00e-09);
	layer.shear_area(1, 1.00e-09);
	beam_material.specific_mass(1);
	beam_material.elastic_modulus(EA);
	disk_material.elastic_modulus(EA);
	disk_material.specific_mass(M / h);
	layer_material.elastic_modulus(1.00e-06);
	layer_material.specific_mass(J - EI / EA);
	//elements
	for(uint32_t i = 0; i < 2 * ne + 2; i++)
	{
		const uint32_t j = i < ne + 2 ? i : i - ne - 1;
		const bool d = i == 0 || i == ne + 1;
		model.mesh()->create_element(fea::mesh::elements::Type::Beam3D, {j, j + 1});
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->section(d ? &disk : i < ne + 1 ? &beam : &layer);
		((fea::mesh::elements::Beam3D*) model.mesh()->element(i))->material(d ? &disk_material : i < ne + 1 ? &beam_material : &layer_material);
	}
	fea::mesh::elements::Beam::shear(true);
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne + 1, dof::Translation_1, Fx);
	model.boundary()->load_case(0)->create_load_node(ne + 1, dof::Translation_3, -Fz);
	model.boundary()->load_case(0)->create_load_node(1, dof::Translation_3, +Fz);
	for(uint32_t i = 0; i < 3; i++)
	{
		model.boundary()->load_case(0)->load_node(i)->time_function(time_function);
	}
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(T);
	model.analysis()->solver_dynamic_nonlinear()->step_max(ns);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne + 1);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-05);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	fea::mesh::elements::Beam::shear(false);
	//save
	model.save_results("Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/data.txt", {
		{ne + 1, dof::Translation_1}, {ne + 1, dof::Translation_2}, {ne + 1, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 3; i++)
	{
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/data.txt", 9, 3 * i);
		validator.item(i)->load_reference("Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/published.dat", 0, i + 1);
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Beam 3D/Dynamic Nonlinear/Flexible Beam With Disks/plot.gp");
}