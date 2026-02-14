rosWorkspaceDirectory=/ros2_ws
rosSourceDirectory=$rosWorkspaceDirectory/src

sourceDirectory=/workspaces/hardware_bridge

if [ ! -e $rosWorkspaceDirectory ]; then
mkdir $rosWorkspaceDirectory
fi

if [ ! -e $rosSourceDirectory ]; then
mkdir $rosSourceDirectory
fi

cd $rosSourceDirectory

# Arg1 package/directory name
# Arg2 source directory path
create_workspace_symlink()
{
	if [ ! -e $rosSourceDirectory/$1 ]; then
		ln -s $2 $rosSourceDirectory/$1
	else
		if [ ! -L $rosSourceDirectory/$1 ]; then
			echo "$1 is in place but is not a symlink"
		else
			echo "$1 in place"
		fi
	fi
}

create_workspace_symlink robot_control_node $sourceDirectory/linux

create_workspace_symlink robot_control_interfaces $sourceDirectory/linux/robot_control_interfaces

create_workspace_symlink gamepad_handler_node $sourceDirectory/linux/gamepad_handler_node
