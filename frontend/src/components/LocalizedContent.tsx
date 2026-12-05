import React from 'react';
import { useLanguage } from '@site/src/context/LanguageContext';

interface LocalizedContentProps {
  children: React.ReactNode;
  lang: 'EN' | 'UR';
}

/**
 * Component to conditionally render content based on the selected language.
 * Usage in MDX:
 * 
 * <LocalizedContent lang="EN">English Text</LocalizedContent>
 * <LocalizedContent lang="UR">Urdu Text</LocalizedContent>
 */
const LocalizedContent: React.FC<LocalizedContentProps> = ({ children, lang }) => {
  const { language } = useLanguage();
  
  if (language !== lang) {
    return null;
  }
  
  return (
    <div style={{ direction: lang === 'UR' ? 'rtl' : 'ltr', textAlign: lang === 'UR' ? 'right' : 'left' }}>
      {children}
    </div>
  );
};

export default LocalizedContent;
