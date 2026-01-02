import React from 'react';
import type RootType from '@theme/Root';
import { HardwareProvider } from '@site/src/context/HardwareContext';
import { LanguageProvider } from '@site/src/context/LanguageContext';
import { AuthProvider } from '@site/src/context/AuthContext';
import { useUserProfile } from '@site/src/hooks/useUserProfile';
import { ChatWidget } from '@site/src/components/Chat';

const RootContent = ({ children }: { children: React.ReactNode }) => {
  // Trigger the profile fetch when the app mounts
  useUserProfile();

  return <>{children}</>;
};

// Default implementation of Root from Docusaurus classic theme
// Wrap the children with AuthProvider, HardwareProvider and LanguageProvider
const Root: typeof RootType = ({ children }) => (
  <AuthProvider>
    <HardwareProvider>
      <LanguageProvider>
        <RootContent>{children}</RootContent>
        <ChatWidget />
      </LanguageProvider>
    </HardwareProvider>
  </AuthProvider>
);

export default Root;


